#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "common/types/Geometry.hpp"

namespace boomBirds::legacy {

/// 旧 landing_ekf_reference.py 的 EkfReferenceSample。
/// TEST-ONLY：没有接触检测、没有飞控读数/发送；样本有效性由 check()/visualValid() 复核。
/// 注意：旧 dataclass 的 epoch/reset_counter 是整型；C++ 用 int64 保留负值以复现 estimator_unavailable。
struct EkfReferenceSample {
    double stamp{0.0};
    Vec2 positionNedXy{Vec2::Zero()};
    bool horizontalPositionValid{false};
    bool constantPositionMode{false};
    double positionAccuracyM{0.0};
    std::int64_t epoch{0};
    std::int64_t resetCounter{0};
    std::optional<double> positionNedZ{};
    std::optional<double> velocityNedZ{};
    bool verticalPositionValid{false};
    std::optional<double> verticalAccuracyM{};
};

struct VisualReference {
    double stamp{0.0};
    Vec2 errorNedXy{Vec2::Zero()};
};

/// 旧 LandingEkfReference：视觉误差与 EKF XY 锚定后，视觉丢失时用 EKF 位移延续。
/// 所有时钟必须同一单调时基；FCU 来源/估计器复位由调用方独立验证。
class LandingEkfReference {
public:
    LandingEkfReference(double maxAgeS, double maxPairSkewS, double maxAccuracyM, double maxDurationS,
                        double maxDisplacementM, double maxSpeedMps);

    void reset();

    /// 旧 check(now, sample)：返回 sample_missing / estimator_unavailable / sample_invalid /
    /// position_stale / position_accuracy / ok，顺序与旧实现一致。
    [[nodiscard]] std::string check(double now, const std::optional<EkfReferenceSample>& sample) const;
    /// 旧 visualValid(now, visual)：缺失/非有限/未来/过期均 false；不依赖 EKF 样本。
    [[nodiscard]] bool visualValid(double now, const std::optional<VisualReference>& visual) const;

    /// 旧 seed(now, visual, sample)：先 reset；样本非法/视觉配对无效/偏斜超限均拒绝，
    /// 成功时 anchor=(sample.stamp, position, visual.error, epoch, reset_counter)，reason=anchored。
    [[nodiscard]] bool seed(double now, const std::optional<VisualReference>& visual,
                            const std::optional<EkfReferenceSample>& sample);
    /// 旧 update(now, sample)：用锚点与当前 EKF XY 计算视觉误差参考；任何失效均 reset 并返回 nullopt。
    [[nodiscard]] std::optional<Vec2> update(double now, const std::optional<EkfReferenceSample>& sample);

    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] bool hasAnchor() const { return anchor_.has_value(); }
    [[nodiscard]] double maxAgeS() const { return maxAge_; }
    [[nodiscard]] double maxPairSkewS() const { return maxPairSkew_; }
    [[nodiscard]] double maxAccuracyM() const { return maxAccuracy_; }
    [[nodiscard]] double maxDurationS() const { return maxDuration_; }
    [[nodiscard]] double maxDisplacementM() const { return maxDisplacement_; }
    [[nodiscard]] double maxSpeedMps() const { return maxSpeed_; }

private:
    struct Anchor {
        double stamp{0.0};
        Vec2 originNedXy{Vec2::Zero()};
        Vec2 errorNedXy{Vec2::Zero()};
        std::int64_t epoch{0};
        std::int64_t resetCounter{0};
    };

    double maxAge_{0.0};
    double maxPairSkew_{0.0};
    double maxAccuracy_{0.0};
    double maxDuration_{0.0};
    double maxDisplacement_{0.0};
    double maxSpeed_{0.0};
    std::optional<Anchor> anchor_;
    std::optional<EkfReferenceSample> previous_;
    std::string reason_{"unseeded"};
};

/// 旧 LandingReferenceSelector：视觉可用时用视觉；丢失后锁存 EKF 到本次降落结束。
/// 视觉一旦失效即切 EKF；EKF 参考失败后本对象保持 failed，直到 reset()（新一次降落）。
class LandingReferenceSelector {
public:
    explicit LandingReferenceSelector(LandingEkfReference reference);

    void reset();
    /// 旧 step(now, visual, sample)：visual 为 nullopt 表示无效/缺失；EKF 样本可为 nullopt。
    [[nodiscard]] std::optional<Vec2> step(double now, const std::optional<VisualReference>& visual,
                                          const std::optional<EkfReferenceSample>& sample);

    [[nodiscard]] const std::string& mode() const { return mode_; }
    [[nodiscard]] const std::string& reason() const { return reason_; }
    [[nodiscard]] LandingEkfReference& reference() { return reference_; }
    [[nodiscard]] const LandingEkfReference& reference() const { return reference_; }
    /// 对应旧投影异常路径直接置 selector.mode = "failed"；其余状态由步进维护。
    void markFailed() { mode_ = "failed"; }

private:
    LandingEkfReference reference_;
    std::string mode_{"visual"};
    std::string reason_{"waiting_for_visual"};
};

}  // namespace boomBirds::legacy
