#include "perception/camera/PoseDepthPairer.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>

namespace boomBirds {
namespace {

using Int64 = std::int64_t;

bool checkedAdd(Int64 a, Int64 b, Int64& out) noexcept {
    if ((b > 0 && a > std::numeric_limits<Int64>::max() - b) ||
        (b < 0 && a < std::numeric_limits<Int64>::min() - b)) {
        return false;
    }
    out = a + b;
    return true;
}

bool checkedSub(Int64 a, Int64 b, Int64& out) noexcept {
    if ((b > 0 && a < std::numeric_limits<Int64>::min() + b) ||
        (b < 0 && a > std::numeric_limits<Int64>::max() + b)) {
        return false;
    }
    out = a - b;
    return true;
}

Int64 clampedAbsDiff(Int64 a, Int64 b) noexcept {
    const std::uint64_t difference = a >= b ? static_cast<std::uint64_t>(a) - static_cast<std::uint64_t>(b)
                                            : static_cast<std::uint64_t>(b) - static_cast<std::uint64_t>(a);
    const auto maxValue = static_cast<std::uint64_t>(std::numeric_limits<Int64>::max());
    return difference > maxValue ? std::numeric_limits<Int64>::max() : static_cast<Int64>(difference);
}

std::string formatSeconds(Int64 nanoseconds) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(4) << (static_cast<double>(nanoseconds) * 1.0e-9);
    return stream.str();
}

/// 单位四元数 SLERP（取短弧）；夹角很小时退化为线性插值后归一化。Eigen 内部按 (x,y,z,w) 存储，公式与顺序无关。
Quaternion slerpShortestArc(const Quaternion& from, const Quaternion& to, double u) {
    Quaternion a = from.normalized();
    Quaternion b = to.normalized();
    double dot = a.dot(b);
    if (dot < 0.0) {
        b.coeffs() = -b.coeffs();
        dot = -dot;
    }
    if (dot > 0.9995) {
        Quaternion result;
        result.coeffs() = (a.coeffs() * (1.0 - u) + b.coeffs() * u).normalized();
        return result.normalized();
    }
    const double theta0 = std::acos(std::clamp(dot, -1.0, 1.0));
    const double theta = theta0 * u;
    Quaternion perpendicular = b;
    perpendicular.coeffs() = b.coeffs() - a.coeffs() * dot;
    perpendicular.normalize();
    Quaternion result;
    result.coeffs() = a.coeffs() * std::cos(theta) + perpendicular.coeffs() * std::sin(theta);
    return result.normalized();
}

}  // namespace

const char* toString(PoseDepthPairKind kind) noexcept {
    return kind == PoseDepthPairKind::Interpolated ? "interpolated" : "nearest";
}

PoseDepthPairer::PoseDepthPairer(PoseDepthPairingConfig config) : config_(config) {
    if (config_.toleranceNs < 0 || config_.poseWaitNs < 0 || config_.depthMaxAgeNs <= 0 ||
        config_.futureToleranceNs < 0 || config_.interpolationMaxGapNs < 0 || config_.poseQueueCapacity == 0) {
        throw std::invalid_argument("invalid pose/depth pairing config: timing values must be non-negative, "
                                    "depthMaxAgeNs positive and poseQueueCapacity non-zero");
    }
    if (config_.toleranceNs >= config_.depthMaxAgeNs) {
        throw std::invalid_argument("pose_depth_tolerance_s must be strictly smaller than depth_max_age_s "
                                    "(capture-time difference vs data age)");
    }
}

Status PoseDepthPairer::addPose(const TimedPose& pose, std::int64_t nowMonoNs) {
    if (!pose.positionWorld.allFinite() || !pose.linearVelocity.allFinite() || !pose.angularVelocity.allFinite() ||
        !isFinite(pose.orientationWorld)) {
        ++counters_.invalidPoseCount;
        return Status::error("位姿含非有限值或非单位四元数，已拒绝");
    }
    if (pose.stampNs <= 0) {
        ++counters_.invalidPoseCount;
        return Status::error("位姿时间戳必须为正，收到 " + std::to_string(pose.stampNs) + " ns");
    }
    Int64 futureLimit = std::numeric_limits<Int64>::max();
    if (!checkedAdd(nowMonoNs, config_.futureToleranceNs, futureLimit)) {
        futureLimit = std::numeric_limits<Int64>::max();
    }
    if (pose.stampNs > futureLimit) {
        ++counters_.gatedPoseCount;
        return Status::error("拒绝未来时间戳的位姿：t=" + formatSeconds(pose.stampNs) + "s > now=" +
                             formatSeconds(nowMonoNs) + "s + " + formatSeconds(config_.futureToleranceNs) + "s");
    }
    if (lastAcceptedPoseNs_.has_value() && pose.stampNs < *lastAcceptedPoseNs_) {
        ++counters_.timeRegressionCount;
        return Status::error("拒绝时间倒退的位姿：t=" + formatSeconds(pose.stampNs) + "s < last=" +
                             formatSeconds(*lastAcceptedPoseNs_) + "s");
    }
    poses_.push_back(pose);
    if (poses_.size() > config_.poseQueueCapacity) {
        const std::size_t excess = poses_.size() - config_.poseQueueCapacity;
        counters_.poseDropCount += excess;
        poses_.erase(poses_.begin(), poses_.begin() + static_cast<std::ptrdiff_t>(excess));
    }
    lastAcceptedPoseNs_ = pose.stampNs;
    return Status::ok();
}

Status PoseDepthPairer::submitDepth(std::int64_t captureStampNs, std::int64_t nowMonoNs) {
    if (captureStampNs <= 0) {
        ++counters_.invalidDepthCount;
        return Status::error("收到非正 header.stamp 的深度帧（" + std::to_string(captureStampNs) + " ns），已丢弃");
    }
    Int64 futureLimit = std::numeric_limits<Int64>::max();
    if (!checkedAdd(nowMonoNs, config_.futureToleranceNs, futureLimit)) {
        futureLimit = std::numeric_limits<Int64>::max();
    }
    if (captureStampNs > futureLimit) {
        ++counters_.gatedDepthCount;
        return Status::error("拒绝未来时间戳的深度帧：t=" + formatSeconds(captureStampNs) + "s > now=" +
                             formatSeconds(nowMonoNs) + "s + " + formatSeconds(config_.futureToleranceNs) + "s");
    }
    if (pending_.has_value()) {
        // 旧实现：只保留最新待处理观测；上一个尚未配上即被替换，计入等待超时。
        ++counters_.waitTimeoutCount;
    }
    pending_ = PendingDepth{captureStampNs, nowMonoNs};
    return Status::ok();
}

std::optional<PairedCameraPose> PoseDepthPairer::tryPair(std::int64_t nowMonoNs) {
    if (!pending_.has_value()) {
        return std::nullopt;
    }
    const PendingDepth pending = *pending_;
    Int64 waited = 0;
    if (!checkedSub(nowMonoNs, pending.receivedNs, waited)) {
        waited = nowMonoNs >= pending.receivedNs ? std::numeric_limits<Int64>::max()
                                                 : std::numeric_limits<Int64>::min();
    }
    if (waited > config_.poseWaitNs) {
        pending_.reset();
        ++counters_.waitTimeoutCount;
        lastNote_ = "pending 深度等待超时（" + formatSeconds(waited) + "s > " +
                    formatSeconds(config_.poseWaitNs) + "s），已淘汰";
        return std::nullopt;
    }
    if (poses_.empty()) {
        return std::nullopt;
    }

    std::optional<std::size_t> beforeIndex;
    std::optional<std::size_t> afterIndex;
    for (std::size_t index = 0; index < poses_.size(); ++index) {
        if (poses_[index].stampNs <= pending.captureNs) {
            beforeIndex = index;
        } else {
            afterIndex = index;
            break;
        }
    }

    const bool canInterpolate = beforeIndex.has_value() && afterIndex.has_value() &&
                                (poses_[*afterIndex].stampNs - poses_[*beforeIndex].stampNs) <=
                                    config_.interpolationMaxGapNs &&
                                poses_[*beforeIndex].stampNs <= pending.captureNs &&
                                pending.captureNs <= poses_[*afterIndex].stampNs;
    PoseDepthPairKind kind = PoseDepthPairKind::Nearest;
    Int64 timeGapNs = 0;
    std::optional<std::size_t> bestIndex;
    if (canInterpolate) {
        kind = PoseDepthPairKind::Interpolated;
        const Int64 gapBefore = pending.captureNs - poses_[*beforeIndex].stampNs;
        const Int64 gapAfter = poses_[*afterIndex].stampNs - pending.captureNs;
        timeGapNs = std::min(gapBefore, gapAfter);
    } else {
        const Int64 beforeGap = beforeIndex.has_value()
                                    ? clampedAbsDiff(poses_[*beforeIndex].stampNs, pending.captureNs)
                                    : std::numeric_limits<Int64>::max();
        const Int64 afterGap = afterIndex.has_value()
                                   ? clampedAbsDiff(poses_[*afterIndex].stampNs, pending.captureNs)
                                   : std::numeric_limits<Int64>::max();
        if (!beforeIndex.has_value() && !afterIndex.has_value()) {
            return std::nullopt;
        }
        if (beforeIndex.has_value() && (!afterIndex.has_value() || beforeGap <= afterGap)) {
            bestIndex = beforeIndex;
            timeGapNs = beforeGap;
        } else {
            bestIndex = afterIndex;
            timeGapNs = afterGap;
        }
    }

    if (timeGapNs > config_.toleranceNs) {
        ++counters_.pairRejectCount;
        pending_.reset();
        lastNote_ = "位姿与深度的采集时间差 " + formatSeconds(timeGapNs) + "s 超出容差 " +
                    formatSeconds(config_.toleranceNs) + "s：拒绝该深度观测";
        return std::nullopt;
    }
    if (waited > config_.depthMaxAgeNs) {
        ++counters_.staleDepthCount;
        pending_.reset();
        lastNote_ = "配对成功但数据已太旧（到达至今 " + formatSeconds(waited) + "s > " +
                    formatSeconds(config_.depthMaxAgeNs) + "s）：拒绝";
        return std::nullopt;
    }

    PairedCameraPose paired;
    paired.observationStampNs = pending.captureNs;
    paired.kind = kind;
    paired.timeGapNs = timeGapNs;
    if (kind == PoseDepthPairKind::Interpolated) {
        const TimedPose& before = poses_[*beforeIndex];
        const TimedPose& after = poses_[*afterIndex];
        const Int64 between = after.stampNs - before.stampNs;
        const double u = between > 0 ? static_cast<double>(pending.captureNs - before.stampNs) /
                                           static_cast<double>(between)
                                     : 0.0;
        paired.positionWorld = before.positionWorld * (1.0 - u) + after.positionWorld * u;
        paired.orientationWorld = slerpShortestArc(before.orientationWorld, after.orientationWorld, u);
        paired.linearVelocity = before.linearVelocity * (1.0 - u) + after.linearVelocity * u;
        paired.angularVelocity = before.angularVelocity * (1.0 - u) + after.angularVelocity * u;
        ++counters_.interpolatedCount;
    } else {
        const TimedPose& best = poses_[*bestIndex];
        paired.positionWorld = best.positionWorld;
        paired.orientationWorld = best.orientationWorld.normalized();
        paired.linearVelocity = best.linearVelocity;
        paired.angularVelocity = best.angularVelocity;
        ++counters_.nearestCount;
    }

    ++counters_.pairCount;
    lastPairGapNs_ = timeGapNs;
    pending_.reset();
    // 清理已用不到的旧位姿（保留一点余量给后续插值），与旧实现一致。
    const Int64 marginBase = std::max(config_.interpolationMaxGapNs, config_.toleranceNs);
    const Int64 margin = marginBase > std::numeric_limits<Int64>::max() / 2 ? std::numeric_limits<Int64>::max()
                                                                           : marginBase * 2;
    Int64 cutoff = std::numeric_limits<Int64>::min();
    if (checkedSub(pending.captureNs, margin, cutoff)) {
        poses_.erase(std::remove_if(poses_.begin(), poses_.end(),
                                    [cutoff](const TimedPose& pose) { return pose.stampNs < cutoff; }),
                     poses_.end());
    }
    return paired;
}

void PoseDepthPairer::reset() {
    poses_.clear();
    pending_.reset();
    lastAcceptedPoseNs_.reset();
    lastPairGapNs_.reset();
    lastNote_.clear();
}

}  // namespace boomBirds
