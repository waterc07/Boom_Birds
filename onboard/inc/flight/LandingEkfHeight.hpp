#pragma once

#include <optional>
#include <string>

#include "flight/LandingEkfReference.hpp"

namespace boomBirds::legacy {

/// 旧 landing_ekf_height.py：降落测试中从测距基准切换到 EKF 垂直位移。
/// TEST-ONLY：无接触检测、无飞控/传感器 I/O；所有输入由调用方注入。
class LandingEkfHeight {
public:
    LandingEkfHeight(double maxAgeS, double maxPairSkewS, double maxAccuracyM, double maxDurationS,
                     double maxSpeedMps, double maxHeightM);

    void reset();
    /// 旧 step(now, sample, range_stamp=None, range_height=None)。
    /// 测距有效时以 (sample.stamp, sample.z, rangeHeight) 重新锚定并返回 rangeHeight；
    /// 测距缺失/配对非法后进入 ekf 模式；failed 后保持失败直到 reset()。
    [[nodiscard]] std::optional<double> step(double now,
                                             const std::optional<EkfReferenceSample>& sample,
                                             const std::optional<double>& rangeStamp = std::nullopt,
                                             const std::optional<double>& rangeHeight = std::nullopt);

    [[nodiscard]] const std::string& mode() const { return mode_; }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] double maxAgeS() const { return maxAge_; }
    [[nodiscard]] double maxPairSkewS() const { return maxPairSkew_; }
    [[nodiscard]] double maxAccuracyM() const { return maxAccuracy_; }
    [[nodiscard]] double maxDurationS() const { return maxDuration_; }
    [[nodiscard]] double maxSpeedMps() const { return maxSpeed_; }
    [[nodiscard]] double maxHeightM() const { return maxHeight_; }

private:
    struct Anchor {
        double stamp{0.0};
        double z{0.0};
        double height{0.0};
        std::int64_t epoch{0};
        std::int64_t resetCounter{0};
    };

    double maxAge_{0.0};
    double maxPairSkew_{0.0};
    double maxAccuracy_{0.0};
    double maxDuration_{0.0};
    double maxSpeed_{0.0};
    double maxHeight_{0.0};
    std::optional<Anchor> anchor_;
    std::optional<EkfReferenceSample> previous_;
    std::string mode_{"range"};
    std::string reason_{"unseeded"};
};

}  // namespace boomBirds::legacy
