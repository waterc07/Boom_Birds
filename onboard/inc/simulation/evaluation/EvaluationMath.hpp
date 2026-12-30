#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace boomBirds::evaluation::detail {

/// 与 numpy.percentile 默认 linear 方法一致：位置 = (n-1)*q，q 取 [0,1]。
inline double percentileLinear(std::vector<double> values, double percentile) {
    if (values.empty()) {
        throw std::invalid_argument("percentile of empty sample");
    }
    if (!(percentile >= 0.0) || !(percentile <= 1.0)) {
        throw std::invalid_argument("percentile must be in [0,1]");
    }
    std::sort(values.begin(), values.end());
    if (values.size() == 1) {
        return values.front();
    }
    const double position = static_cast<double>(values.size() - 1) * percentile;
    const std::size_t lower = static_cast<std::size_t>(std::floor(position));
    const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
    if (lower == upper) {
        return values[lower];
    }
    const double fraction = position - static_cast<double>(lower);
    return values[lower] * (1.0 - fraction) + values[upper] * fraction;
}

/// Python (expr + m) % m 对正 m 的非负余数；用于角度归一化，避免 C++ fmod 的负数分支。
inline double positiveModulo(double value, double modulus) {
    double remainder = std::fmod(value, modulus);
    if (remainder < 0.0) {
        remainder += modulus;
    }
    return remainder;
}

/// 旧 evaluation.return.wrap / track_score 航向差：结果在 [-180, 180)。
inline double wrapDegrees180(double degreesValue) {
    return positiveModulo(degreesValue + 180.0, 360.0) - 180.0;
}

/// 旧 navigation.global.wrap：结果在 [-pi, pi)。
inline double wrapRadiansPi(double radiansValue) {
    constexpr double kPi = 3.14159265358979323846;
    return positiveModulo(radiansValue + kPi, 2.0 * kPi) - kPi;
}

/// 限定小数位，四舍五入采用 nearbyint（默认 round-to-nearest-even，接近旧 Python round）。
inline double roundDecimal(double value, int digits) {
    if (!std::isfinite(value)) {
        return value;
    }
    double scale = 1.0;
    for (int index = 0; index < digits; ++index) {
        scale *= 10.0;
    }
    return std::nearbyint(value * scale) / scale;
}

}  // namespace boomBirds::evaluation::detail
