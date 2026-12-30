#include "navigation/trajectory/PathTiming.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds::navigation {
namespace {

[[nodiscard]] std::string indexLabel(const char* what, std::size_t index) {
    return std::string(what) + "[" + std::to_string(index) + "]";
}

[[nodiscard]] double horizontalNorm(const Vec3& value) {
    return Vec2{value.x(), value.y()}.norm();
}

[[nodiscard]] Vec2 horizontalPart(const Vec3& value) { return Vec2{value.x(), value.y()}; }

void validateFiniteVector(const Vec3& value, const char* name, std::size_t index) {
    if (!value.allFinite()) {
        throw TrajectoryError(indexLabel(name, index) + " contains a non-finite component");
    }
}

void validateFinitePoint(const Vec2& value, const char* what) {
    if (!value.allFinite()) {
        throw TrajectoryError(std::string(what) + " must be finite");
    }
}

void validateCloud(const std::vector<Vec2>& cloud, const char* what) {
    for (std::size_t i = 0; i < cloud.size(); ++i) {
        if (!cloud[i].allFinite()) {
            throw TrajectoryError(indexLabel(what, i) + " must be finite");
        }
    }
}

/// 旧 .94*scale²*a + 1.2*scale*v 的水平范数最大值。
[[nodiscard]] double turnDemand(const PathSamples& path, double scale) {
    double maximum = 0.0;
    for (std::size_t i = 0; i < path.size(); ++i) {
        const Vec3 demand =
            kTurnThrustGain * (scale * scale) * path.a[i] + kTurnDragGain * scale * path.v[i];
        maximum = std::max(maximum, horizontalNorm(demand));
    }
    return maximum;
}

/// 与 numpy.mgrid[start:stop:step] 相同：值 = start + i*step，个数 ceil((stop-start)/step)。
[[nodiscard]] std::vector<double> gridValues(double start, double stop, double step) {
    const double span = stop - start;
    if (!(span > 0.0)) {
        return {};
    }
    const double countValue = std::ceil(span / step);
    if (!(countValue > 0.0) || !std::isfinite(countValue)) {
        return {};
    }
    const auto count = static_cast<std::size_t>(countValue);
    std::vector<double> values;
    values.reserve(count);
    for (std::size_t i = 0; i < count; ++i) {
        values.push_back(start + static_cast<double>(i) * step);
    }
    return values;
}

[[nodiscard]] double medianOf(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    const std::size_t count = values.size();
    if (count % 2 == 1) {
        return values[count / 2];
    }
    return 0.5 * (values[count / 2 - 1] + values[count / 2]);
}

[[nodiscard]] double minDistanceTo(const std::vector<Vec2>& points, const Vec2& query) {
    double best = std::numeric_limits<double>::infinity();
    for (const Vec2& point : points) {
        best = std::min(best, (point - query).norm());
    }
    return best;
}

}  // namespace

void PathSamples::validate() const {
    if (t.empty()) {
        throw TrajectoryError("path must contain at least one sample");
    }
    if (p.size() != t.size() || v.size() != t.size() || a.size() != t.size()) {
        throw TrajectoryError("path p/v/a sizes must equal t size");
    }
    for (std::size_t i = 0; i < t.size(); ++i) {
        if (!std::isfinite(t[i])) {
            throw TrajectoryError(indexLabel("t", i) + " must be finite");
        }
        if (i > 0 && !(t[i] > t[i - 1])) {
            throw TrajectoryError(indexLabel("t", i) + " must be strictly greater than previous time");
        }
        validateFiniteVector(p[i], "p", i);
        validateFiniteVector(v[i], "v", i);
        validateFiniteVector(a[i], "a", i);
    }
}

Vec3 samplePathVector(const PathSamples& path, double tSeconds, PathField field) {
    path.validate();
    if (path.size() < 2) {
        throw TrajectoryError("samplePath requires at least two samples");
    }
    if (!std::isfinite(tSeconds)) {
        throw TrajectoryError("samplePath time must be finite");
    }
    const std::vector<double>& times = path.t;
    const auto it = std::lower_bound(times.begin(), times.end(), tSeconds);
    std::size_t index = static_cast<std::size_t>(it - times.begin());
    index = std::clamp<std::size_t>(index, 1, times.size() - 1);
    double alpha = (tSeconds - times[index - 1]) / (times[index] - times[index - 1]);
    alpha = std::clamp(alpha, 0.0, 1.0);
    const std::vector<Vec3>* selected = nullptr;
    switch (field) {
        case PathField::Position: selected = &path.p; break;
        case PathField::Velocity: selected = &path.v; break;
        case PathField::Acceleration: selected = &path.a; break;
    }
    return (1.0 - alpha) * (*selected)[index - 1] + alpha * (*selected)[index];
}

Vec2 samplePath(const PathSamples& path, double tSeconds, PathField field) {
    return horizontalPart(samplePathVector(path, tSeconds, field));
}

double cruiseLimit(double maxRangeM) {
    if (!std::isfinite(maxRangeM)) {
        throw TrajectoryError("cruise range must be finite");
    }
    const double a = kCruiseDecelerationMps2;
    const double delay = kCruiseResponseDelayS;
    const double usable = std::max(0.0, maxRangeM - kCruiseReserveM);
    return std::sqrt((a * delay) * (a * delay) + 2.0 * a * usable) - a * delay;
}

double modeLimit(int tmfZonesPerSide) {
    if (tmfZonesPerSide != 16 && tmfZonesPerSide != 32) {
        throw TrajectoryError("TMF zones per side must be 16 or 32");
    }
    // 16×16 以 3 m 作为制动预算；32×32 以 2.3 m。
    return cruiseLimit(tmfZonesPerSide == 16 ? 3.0 : 2.3);
}

double obstacleSpeed(int tmfZonesPerSide, bool customBoxes) {
    const double speed = modeLimit(tmfZonesPerSide);
    // 自定义箱体旁急停转向会积累横向误差；旧实现固定压到 2.295 m/s。
    return customBoxes ? std::min(kCustomBoxSpeedCapMps, speed) : speed;
}

double obstacleSpeed(const ObstacleOptions& options) {
    return obstacleSpeed(options.tmfZonesPerSide, options.customBoxes);
}

std::optional<PathSamples> retimeTurn(const PathSamples& path) {
    path.validate();
    if (path.size() < 2) {
        throw TrajectoryError("retimeTurn requires at least two samples");
    }
    if (turnDemand(path, 1.0) <= kTurnThrustLimit) {
        return path;
    }
    double low = 0.0;
    double high = 1.0;
    for (int iteration = 0; iteration < 9; ++iteration) {
        const double middle = 0.5 * (low + high);
        if (turnDemand(path, middle) > kTurnThrustLimit) {
            high = middle;
        } else {
            low = middle;
        }
    }
    if (!(low > 0.0)) {
        return std::nullopt;
    }
    PathSamples adjusted;
    const std::size_t count = path.size();
    adjusted.t.resize(count);
    adjusted.v.resize(count);
    adjusted.a.resize(count);
    adjusted.p = path.p;  // 几何路径逐点保持。
    const double startTime = path.t.front();
    for (std::size_t i = 0; i < count; ++i) {
        // 保留绝对起始时刻；旧实现假设 t0=0（t/lo），非零起点时等价于平移修正。
        adjusted.t[i] = startTime + (path.t[i] - startTime) / low;
        adjusted.v[i] = path.v[i] * low;
        adjusted.a[i] = path.a[i] * (low * low);
    }
    return adjusted;
}

std::optional<PathSamples> retimeDock(const PathSamples& path) {
    path.validate();
    if (path.size() < 2) {
        throw TrajectoryError("retimeDock requires at least two samples");
    }
    const double endSpeed = horizontalNorm(path.v.back());
    if (endSpeed <= kDockFinalSpeedMps) {
        return retimeTurn(path);
    }
    const double startTime = path.t.front();
    const double duration = std::min(kDockRampMaxDurationS, path.t.back() - startTime);
    if (!(duration > 0.0)) {
        throw TrajectoryError("retimeDock ramp duration must be positive");
    }
    const std::size_t count = path.size();
    const double reduction = 1.0 - kDockFinalSpeedMps / endSpeed;
    PathSamples ramp;
    ramp.t.resize(count);
    ramp.v.resize(count);
    ramp.a.resize(count);
    ramp.p = path.p;
    std::vector<double> rates(count, 1.0);
    for (std::size_t i = 0; i < count; ++i) {
        // phase=1 在末点，0 在末段窗口起点；平滑三次曲线把速率从 1 降到 .18/endSpeed。
        const double phase =
            std::clamp(1.0 + (path.t[i] - path.t.back()) / duration, 0.0, 1.0);
        const double rate = 1.0 - reduction * phase * phase * (3.0 - 2.0 * phase);
        const double slope = -6.0 * reduction * phase * (1.0 - phase) / duration;
        rates[i] = rate;
        ramp.v[i] = path.v[i] * rate;
        ramp.a[i] = path.a[i] * (rate * rate) + path.v[i] * (rate * slope);
    }
    ramp.t[0] = startTime;
    for (std::size_t i = 1; i < count; ++i) {
        const double step =
            2.0 * (path.t[i] - path.t[i - 1]) / (rates[i] + rates[i - 1]);
        ramp.t[i] = ramp.t[i - 1] + step;
    }
    return retimeTurn(ramp);
}

PathSamples cruiseMiddle(const PathSamples& path, double vmaxMps) {
    path.validate();
    if (path.size() < 2) {
        throw TrajectoryError("cruiseMiddle requires at least two samples");
    }
    if (!(std::isfinite(vmaxMps) && vmaxMps > 0.0)) {
        throw TrajectoryError("cruiseMiddle vmax must be finite and > 0");
    }
    const double startTime = path.t.front();
    const double duration = path.t.back() - startTime;
    if (duration < kCruiseMiddleMinDurationS) {
        return path;
    }
    const std::size_t count = path.size();
    constexpr double kFactors[] = {0.90, 0.60, 0.30};
    constexpr double kPi = std::numbers::pi;
    for (const double factor : kFactors) {
        std::vector<double> rates(count, 1.0);
        std::vector<Vec3> velocity(count);
        std::vector<Vec3> acceleration(count);
        bool withinLimits = true;
        for (std::size_t i = 0; i < count; ++i) {
            const double phase = kPi * (path.t[i] - startTime) / duration;
            const double sine = std::sin(phase);
            const double rate = 1.0 + factor * sine * sine;
            const double slope = factor * kPi / duration * std::sin(2.0 * phase);
            rates[i] = rate;
            velocity[i] = path.v[i] * rate;
            acceleration[i] = path.a[i] * (rate * rate) + path.v[i] * (rate * slope);
            const Vec3 thrust =
                kTurnThrustGain * acceleration[i] + kTurnDragGain * velocity[i];
            if (horizontalNorm(velocity[i]) > vmaxMps ||
                horizontalNorm(acceleration[i]) > kCruiseMiddleAccelLimitMps2 ||
                horizontalNorm(thrust) > kTurnThrustLimit) {
                withinLimits = false;
                break;
            }
        }
        if (!withinLimits) {
            continue;
        }
        PathSamples adjusted;
        adjusted.t.resize(count);
        adjusted.v = velocity;
        adjusted.a = acceleration;
        adjusted.p = path.p;
        adjusted.t[0] = startTime;
        for (std::size_t i = 1; i < count; ++i) {
            const double step =
                (path.t[i] - path.t[i - 1]) * 0.5 * (1.0 / rates[i] + 1.0 / rates[i - 1]);
            adjusted.t[i] = adjusted.t[i - 1] + step;
        }
        return adjusted;
    }
    return path;
}

double legClock(const PathSamples& path, double ageSeconds, double dtSeconds,
                const Vec2& positionEnuM) {
    if (!std::isfinite(ageSeconds) || !std::isfinite(dtSeconds)) {
        throw TrajectoryError("legClock age/dt must be finite");
    }
    validateFinitePoint(positionEnuM, "legClock position");
    if (path.empty() || dtSeconds <= 0.0) {
        return ageSeconds;
    }
    path.validate();
    const Vec2 sampledPosition = samplePath(path, ageSeconds, PathField::Position);
    const Vec2 sampledVelocity = samplePath(path, ageSeconds, PathField::Velocity);
    const double speed = sampledVelocity.norm();
    if (speed < 0.30) {
        return ageSeconds;
    }
    const double lag = (sampledPosition - positionEnuM).dot(sampledVelocity) / speed;
    const double delay = std::min(0.9 * dtSeconds, std::max(0.0, lag - 0.07) / speed);
    return ageSeconds - delay;
}

std::vector<Vec2> lateralClearance(const std::vector<Vec2>& cloud, const Vec2& startEnuM,
                                   const Vec2& goalEnuM) {
    validateCloud(cloud, "cloud");
    validateFinitePoint(startEnuM, "start");
    validateFinitePoint(goalEnuM, "goal");
    const Vec2 delta = goalEnuM - startEnuM;
    const double length = delta.norm();
    if (length < 1.4 || cloud.empty()) {
        return cloud;
    }
    const Vec2 unit = delta / length;
    const Vec2 normal{unit.y(), -unit.x()};
    std::vector<Vec2> middle;
    for (const Vec2& point : cloud) {
        const Vec2 relative = point - startEnuM;
        const double along = relative.dot(unit);
        const double side = relative.dot(normal);
        if (along > 0.60 && along < length - 0.65 && std::abs(side) < 0.60) {
            middle.push_back(point);
        }
    }
    if (middle.empty()) {
        return cloud;
    }
    std::vector<Vec2> enlarged = cloud;
    enlarged.reserve(cloud.size() + middle.size() * 6);
    constexpr double kOffsets[] = {-0.21, -0.14, -0.07, 0.07, 0.14, 0.21};
    for (const double offset : kOffsets) {
        for (const Vec2& point : middle) {
            enlarged.push_back(point + normal * offset);
        }
    }
    return enlarged;
}

std::vector<Vec2> shadowVolume(const std::vector<Vec2>& cloud, const Vec2& originEnuM,
                               const Vec2& unit, double lengthM,
                               const ShadowVolumeOptions& options) {
    validateCloud(cloud, "cloud");
    validateFinitePoint(originEnuM, "origin");
    validateFinitePoint(unit, "unit");
    if (!std::isfinite(lengthM) || !(lengthM > 0.0)) {
        throw TrajectoryError("shadowVolume length must be finite and > 0");
    }
    if (std::abs(unit.norm() - 1.0) > 1.0e-6) {
        throw TrajectoryError("shadowVolume unit direction must be normalized");
    }
    if (options.previousPath != nullptr) {
        if (options.previousPath->empty()) {
            throw TrajectoryError("shadowVolume previous path must not be empty when provided");
        }
        validateCloud(*options.previousPath, "previousPath");
    }
    if (options.sweep != nullptr) {
        validateCloud(*options.sweep, "sweep");
    }
    const Vec2 normal{unit.y(), -unit.x()};

    std::vector<Vec2> local;
    local.reserve(cloud.size());
    for (const Vec2& point : cloud) {
        const Vec2 relative = point - originEnuM;
        local.emplace_back(relative.dot(unit), relative.dot(normal));
    }
    std::vector<double> lateralSamples;
    double start = std::numeric_limits<double>::infinity();
    double finish = -std::numeric_limits<double>::infinity();
    for (const Vec2& point : local) {
        if (std::abs(point.y()) < 0.32 && point.x() > 0.30 && point.x() < lengthM - 0.52) {
            start = std::min(start, point.x());
            finish = std::max(finish, point.x());
            lateralSamples.push_back(point.y());
        }
    }
    if (lateralSamples.empty()) {
        return cloud;
    }
    double lateral = medianOf(lateralSamples);
    if (options.previousPath != nullptr) {
        // 旧侧仍可用时，在另一侧多预留一格：取旧样条上横向偏移最大的点作为换轨侧。
        double largest = -1.0;
        std::size_t largestIndex = 0;
        for (std::size_t i = 0; i < options.previousPath->size(); ++i) {
            const double offset = ((*options.previousPath)[i] - originEnuM).dot(normal);
            if (std::abs(offset) > largest) {
                largest = std::abs(offset);
                largestIndex = i;
            }
        }
        lateral = -((*options.previousPath)[largestIndex] - originEnuM).dot(normal);
    }
    const double bias = std::clamp(lateral, -0.075, 0.075);
    const double end = std::min(lengthM - 0.83, std::max(finish, start + 1.75));
    if (end <= start) {
        return cloud;
    }
    double left = bias - 0.56;
    double right = bias + 0.56;

    if (options.sweep != nullptr && !options.sweep->empty() && options.previousPath == nullptr) {
        // 盲区一侧紧邻灯靶扫掠面时把窄缝合并：30×16 个查询点，最近距离 <0.275 m 视为阻挡。
        const std::vector<double> alongValues = gridValues(0.4, 1.31, 0.1);
        const std::vector<double> acrossValues = gridValues(0.5, 0.86, 0.05);
        bool blockedNegative = false;
        bool blockedPositive = false;
        for (const double along : alongValues) {
            for (const double across : acrossValues) {
                const Vec2 base = originEnuM + along * unit;
                if (!blockedNegative &&
                    minDistanceTo(*options.sweep, base - across * normal) < 0.275) {
                    blockedNegative = true;
                }
                if (!blockedPositive &&
                    minDistanceTo(*options.sweep, base + across * normal) < 0.275) {
                    blockedPositive = true;
                }
            }
        }
        if (blockedNegative && !blockedPositive) {
            left = -0.94;
            right = 0.52;
        } else if (!blockedNegative && blockedPositive) {
            left = -0.52;
            right = 0.94;
        }
    }

    const std::vector<double> alongGrid = gridValues(start, end + 0.03, 0.07);
    const std::vector<double> acrossGrid = gridValues(left, right + 0.03, 0.07);
    std::vector<Vec2> shadow;
    shadow.reserve(alongGrid.size() * acrossGrid.size());
    for (const double along : alongGrid) {
        for (const double across : acrossGrid) {
            shadow.emplace_back(along, across);
        }
    }
    if (options.previousPath != nullptr && options.sweep != nullptr && std::abs(lateral) > 0.32 &&
        alongGrid.size() > 8 && !acrossGrid.empty()) {
        // 换轨时末箱可能仍被前箱挡住：在已选绕行侧多留两格，保持近端 8 格不变。
        const double side = lateral > 0.0 ? -1.0 : 1.0;
        const double edgeAcross = side < 0.0 ? acrossGrid.front() : acrossGrid.back();
        for (std::size_t i = 8; i < alongGrid.size(); ++i) {
            shadow.emplace_back(alongGrid[i], edgeAcross + side * 0.07);
        }
        for (std::size_t i = 8; i < alongGrid.size(); ++i) {
            shadow.emplace_back(alongGrid[i], edgeAcross + side * 0.14);
        }
    }

    std::vector<Vec2> result = cloud;
    result.reserve(cloud.size() + shadow.size());
    for (const Vec2& point : shadow) {
        result.push_back(originEnuM + point.x() * unit + point.y() * normal);
    }
    return result;
}

bool abruptTurn(const PathSamples& path, const PathSamples& previous, double ageSeconds,
                double elapsedSeconds) {
    path.validate();
    previous.validate();
    if (!std::isfinite(ageSeconds) || !std::isfinite(elapsedSeconds)) {
        throw TrajectoryError("abruptTurn age/elapsed must be finite");
    }
    constexpr double kHorizons[] = {0.28, 0.55};
    for (const double horizon : kHorizons) {
        const Vec2 current = samplePath(path, ageSeconds + horizon, PathField::Velocity);
        const Vec2 old = samplePath(previous, elapsedSeconds + horizon, PathField::Velocity);
        const double scale = current.norm() * old.norm();
        if (scale > 0.08 && old.dot(current) < 0.76 * scale) {
            return true;
        }
    }
    return false;
}

}  // namespace boomBirds::navigation
