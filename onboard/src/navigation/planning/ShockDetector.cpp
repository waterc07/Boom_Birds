#include "navigation/planning/ShockDetector.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace boomBirds::navigation {

namespace {

bool sampleFinite(const ImuSample& sample) {
    return sample.gyroRadps.allFinite() && sample.accelMps2.allFinite();
}

/// 返回主轴去均值样本与符号翻转次数；主轴按总体标准差最大选择（对应 numpy std/argmax）。
struct AxisVariation {
    std::vector<double> centered;
    double stdDev{0.0};
    int signChanges{0};
};

using WindowSample = std::pair<RuntimeTime, Vec3>;

AxisVariation axisVariation(const std::vector<WindowSample>& window) {
    AxisVariation result;
    if (window.size() < 2) {
        return result;
    }
    Vec3 sum = Vec3::Zero();
    for (const WindowSample& sample : window) {
        sum += sample.second;
    }
    const Vec3 mean = sum / static_cast<double>(window.size());
    int bestAxis = 0;
    double bestStdDev = -1.0;
    for (int axis = 0; axis < 3; ++axis) {
        double variance = 0.0;
        for (const WindowSample& sample : window) {
            const double delta = sample.second[axis] - mean[axis];
            variance += delta * delta;
        }
        variance /= static_cast<double>(window.size());
        const double stdDev = std::sqrt(variance);
        if (stdDev > bestStdDev) {
            bestStdDev = stdDev;
            bestAxis = axis;
        }
    }
    result.stdDev = bestStdDev;
    result.centered.reserve(window.size());
    for (const WindowSample& sample : window) {
        result.centered.push_back(sample.second[bestAxis] - mean[bestAxis]);
    }
    for (std::size_t i = 1; i < result.centered.size(); ++i) {
        // numpy.signbit：负值为 true，0/正值为 false；diff 统计相邻符号位变化。
        if ((result.centered[i] < 0.0) != (result.centered[i - 1] < 0.0)) {
            ++result.signChanges;
        }
    }
    return result;
}

}  // namespace

const char* toString(ShockEvent event) {
    switch (event) {
        case ShockEvent::None: return "none";
        case ShockEvent::Impact: return "impact";
        case ShockEvent::Vibration: return "vibration";
    }
    return "unknown";
}

ShockDetector::ShockDetector(ShockConfig config) : config_(config) {}

void ShockDetector::reset() {
    last_.reset();
    turnAt_.reset();
    quietSince_.reset();
    vibrationWindow_.clear();
    peakAccelMps2_ = 0.0;
    peakSpinRadps_ = 0.0;
    quiet_ = false;
    rangeStable_ = false;
}

ShockObservation ShockDetector::detect(RuntimeTime now, std::span<const ImuSample> imuWindow) {
    ShockObservation observation;
    const std::size_t begin = imuWindow.size() > config_.maxRawSamples
                                  ? imuWindow.size() - config_.maxRawSamples
                                  : 0;
    const RuntimeTime windowStart = now - config_.detectWindow;
    const RuntimeTime lower = last_.has_value() ? std::max(*last_, windowStart) : windowStart;
    std::vector<ImuSample> raw;
    raw.reserve(std::min<std::size_t>(imuWindow.size() - begin, 64));
    for (std::size_t i = begin; i < imuWindow.size(); ++i) {
        const ImuSample& sample = imuWindow[i];
        if (!(sample.stamp > lower) || sample.stamp > now) {
            continue;
        }
        if (!sampleFinite(sample)) {
            continue;  // 非有限 IMU 不得被当作安静样本；全部无效时保持 quiet=false。
        }
        raw.push_back(sample);
    }
    if (raw.empty()) {
        // 旧实现无样本时直接 quiet=rangeStable=False；不覆盖 peak/spin/turnAt。
        quiet_ = false;
        rangeStable_ = false;
        quietSince_.reset();
        observation.quiet = false;
        observation.rangeStable = false;
        observation.turnDetected = false;
        observation.turnActive =
            turnAt_.has_value() && (now - *turnAt_) < config_.turnActiveWindow;
        observation.peakAccelMps2 = peakAccelMps2_;
        observation.peakSpinRadps = peakSpinRadps_;
        observation.lastSampleStamp = last_;
        observation.turnStamp = turnAt_;
        return observation;
    }
    last_ = raw.back().stamp;

    double peakAccel = 0.0;
    double peakSpin = 0.0;
    double peakHorizontalSpin = 0.0;
    for (const ImuSample& sample : raw) {
        peakAccel = std::max(peakAccel, sample.accelMps2.norm());
        peakSpin = std::max(peakSpin, sample.gyroRadps.norm());
        peakHorizontalSpin = std::max(peakHorizontalSpin, sample.gyroRadps.head<2>().norm());
    }
    peakAccelMps2_ = peakAccel;
    peakSpinRadps_ = peakSpin;
    bool turnDetected = false;
    if (peakSpin > config_.turnSpinRadps) {
        turnAt_ = now;
        turnDetected = true;
    }
    // 回稳阈值与测距可用阈值分离（滞回）：转向搜索时偏航率可超过 quiet 门限；
    // 仅当横滚/俯仰角速度也足够小时才认为斜距可用于高度恢复。
    quiet_ = peakAccel < config_.quietAccelMps2 && peakSpin < config_.quietSpinRadps;
    rangeStable_ = quiet_ ||
                   (peakAccel < config_.rangeStableQuietAccelMps2 &&
                    peakSpin < config_.rangeStableSpinRadps &&
                    peakHorizontalSpin < config_.rangeStableHorizontalSpinRadps);
    if (quiet_) {
        if (!quietSince_.has_value()) {
            quietSince_ = now;
        }
    } else {
        quietSince_.reset();
    }

    for (const ImuSample& sample : raw) {
        vibrationWindow_.emplace_back(sample.stamp, sample.accelMps2);
    }
    while (!vibrationWindow_.empty() && now - vibrationWindow_.front().first > config_.detectWindow) {
        vibrationWindow_.pop_front();
    }

    if (peakAccel >= config_.impactAccelMps2 || peakSpin >= config_.impactSpinRadps ||
        (peakAccel >= config_.impactComboAccelMps2 && peakSpin >= config_.impactComboSpinRadps)) {
        observation.event = ShockEvent::Impact;
    } else if (vibrationWindow_.size() >= config_.vibrationMinSamples &&
               vibrationWindow_.back().first - vibrationWindow_.front().first >=
                   config_.vibrationSpanMin) {
        std::vector<WindowSample> samples(vibrationWindow_.begin(), vibrationWindow_.end());
        const AxisVariation variation = axisVariation(samples);
        if (variation.stdDev > config_.vibrationStdThresholdMps2 &&
            variation.signChanges >= config_.vibrationMinSignChanges) {
            observation.event = ShockEvent::Vibration;
        }
    }

    observation.quiet = quiet_;
    observation.rangeStable = rangeStable_;
    observation.turnDetected = turnDetected;
    observation.turnActive =
        turnAt_.has_value() && (now - *turnAt_) < config_.turnActiveWindow;
    observation.peakAccelMps2 = peakAccelMps2_;
    observation.peakSpinRadps = peakSpinRadps_;
    observation.quietDurationS =
        (quiet_ && quietSince_.has_value())
            ? static_cast<double>((now - *quietSince_).count()) * 1.0e-9
            : 0.0;
    observation.stabilized = quiet_ && observation.quietDurationS >=
                                           static_cast<double>(config_.quietHold.count()) * 1.0e-9;
    observation.lastSampleStamp = last_;
    observation.turnStamp = turnAt_;
    return observation;
}

}  // namespace boomBirds::navigation
