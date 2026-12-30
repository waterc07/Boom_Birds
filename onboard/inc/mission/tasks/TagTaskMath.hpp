#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace boomBirds::tagTask {

/// 旧 tag_flight_task.py:smoothSegment 的原样移植（五次平滑段，返回归一化位置/速度/加速度）。
struct ProfileSample {
    double s{0.0};
    double ds{0.0};
    double dds{0.0};
};

[[nodiscard]] inline ProfileSample smoothSegment(double elapsed, double duration) {
    const double u = std::min(1.0, std::max(0.0, elapsed / duration));
    const double u2 = u * u;
    const double u3 = u2 * u;
    const double u4 = u3 * u;
    const double u5 = u4 * u;
    ProfileSample out;
    out.s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5;
    out.ds = (30.0 * u2 - 60.0 * u3 + 30.0 * u4) / duration;
    out.dds = (60.0 * u - 180.0 * u2 + 120.0 * u3) / (duration * duration);
    return out;
}

/// 旧 trapezoidDuration：无距离返回 0.02 s；峰值速度有界为 min(speed, sqrt(distance*accel))。
[[nodiscard]] inline double trapezoidDuration(double distance, double speed, double acceleration) {
    if (distance <= 0.0) {
        return 0.02;
    }
    const double peak = std::min(speed, std::sqrt(distance * acceleration));
    return distance / peak + peak / acceleration;
}

/// 旧 trapezoidSegment 的原样移植（归一化位置/速度/加速度）。
[[nodiscard]] inline ProfileSample trapezoidSegment(double elapsed, double distance, double speed,
                                                   double acceleration) {
    if (distance <= 0.0) {
        return ProfileSample{1.0, 0.0, 0.0};
    }
    const double peak = std::min(speed, std::sqrt(distance * acceleration));
    const double ramp = peak / acceleration;
    const double duration = distance / peak + ramp;
    const double t = std::max(0.0, elapsed);
    if (t >= duration) {
        return ProfileSample{1.0, 0.0, 0.0};
    }
    double p = 0.0;
    double v = 0.0;
    double a = 0.0;
    if (t < ramp) {
        p = 0.5 * acceleration * t * t;
        v = acceleration * t;
        a = acceleration;
    } else if (t < duration - ramp) {
        p = 0.5 * peak * ramp + peak * (t - ramp);
        v = peak;
        a = 0.0;
    } else {
        const double remaining = duration - t;
        p = distance - 0.5 * acceleration * remaining * remaining;
        v = acceleration * remaining;
        a = -acceleration;
    }
    return ProfileSample{p / distance, v / distance, a / distance};
}

/// 旧 consecutiveSamples：同一身份的新样本递增；首帧/间隔越界/回退重置为 1。
[[nodiscard]] inline int consecutiveSamples(std::optional<double> previousStamp, int samples,
                                           double stamp, double timeoutS) {
    if (previousStamp.has_value() && stamp - *previousStamp > 0.0 &&
        stamp - *previousStamp <= timeoutS) {
        return samples + 1;
    }
    return 1;
}

/// 旧 attitude_control.wrap：atan2(sin, cos)，结果在 [-pi, pi]。
[[nodiscard]] inline double wrapAngle(double angle) {
    return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace boomBirds::tagTask
