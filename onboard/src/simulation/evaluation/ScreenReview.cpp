#include "simulation/evaluation/ScreenReview.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "simulation/evaluation/EvaluationMath.hpp"

namespace boomBirds::evaluation {
namespace {

constexpr std::int64_t kMaxReadyDelayNs = 150000000;
constexpr double kScreenWidth = 640.0;
constexpr double kScreenHeight = 480.0;

[[nodiscard]] std::int64_t microsKey(double timeS) {
    return static_cast<std::int64_t>(std::nearbyint(timeS * 1.0e6));
}

}  // namespace

ScreenEvidence buildScreenEvidence(const std::vector<ScreenRecord>& records,
                                   const std::vector<std::pair<double, std::int64_t>>& cycles, double returnedS) {
    if (!std::isfinite(returnedS)) {
        throw std::invalid_argument("returned time must be finite");
    }
    ScreenEvidence evidence;
    for (const auto& record : records) {
        if (evidence.records.find(record.frame) != evidence.records.end()) {
            throw std::invalid_argument("invalid screen frame");
        }
        evidence.records.emplace(record.frame, record);
    }
    for (const auto& [timeS, startNs] : cycles) {
        if (!std::isfinite(timeS)) {
            throw std::invalid_argument("loop cycle time must be finite");
        }
        evidence.cycleStartNsByMicros[microsKey(timeS)] = startNs;
    }
    const auto cutoff = evidence.cycleStartNsByMicros.find(microsKey(returnedS));
    if (cutoff == evidence.cycleStartNsByMicros.end()) {
        throw std::invalid_argument("returned time has no loop cycle");
    }
    evidence.cutoffNs = cutoff->second;
    return evidence;
}

std::optional<ScreenReviewResult> evaluateScreenSample(const ScreenEvidence& evidence, const ScreenSample& sample,
                                                       const std::string& kind, const std::string& side,
                                                       const ScreenImageDigests& imageDigests) {
    const auto recordIt = evidence.records.find(sample.frame);
    if (recordIt == evidence.records.end()) {
        return std::nullopt;
    }
    const ScreenRecord& record = recordIt->second;
    if (record.stampS != sample.stampS) {
        return std::nullopt;
    }
    const auto cycle = evidence.cycleStartNsByMicros.find(microsKey(sample.controlS));
    if (cycle == evidence.cycleStartNsByMicros.end()) {
        return std::nullopt;
    }
    const std::int64_t controlNs = cycle->second;
    if (!(controlNs <= record.submitNs && record.submitNs <= record.readyNs &&
          record.readyNs <= evidence.cutoffNs)) {
        return std::nullopt;
    }
    if (record.readyNs - controlNs > kMaxReadyDelayNs) {
        return std::nullopt;
    }
    // 旧实现逐文件检查 is_symlink/isfile/sha256；适配器只在常规非符号链接文件上给出摘要。
    if (!imageDigests.frontSha256.has_value() || *imageDigests.frontSha256 != record.photoSha256 ||
        !imageDigests.overlaySha256.has_value() || *imageDigests.overlaySha256 != record.overlaySha256) {
        return std::nullopt;
    }

    double best = 0.0;
    for (const auto& detection : record.detections) {
        if (detection.kind == kind && detection.side.has_value() && *detection.side == side &&
            detection.x >= 0.0 && detection.x < detection.x + detection.width &&
            detection.x + detection.width <= kScreenWidth && detection.y >= 0.0 &&
            detection.y < detection.y + detection.height && detection.y + detection.height <= kScreenHeight &&
            detection.score > 0.0 && detection.score <= 1.0) {
            best = std::max(best, detection.score);
        }
    }
    const double delayMs = detail::roundDecimal(static_cast<double>(record.readyNs - controlNs) / 1.0e6, 3);
    ScreenReviewResult result;
    if (best > 0.0) {
        result.scene = kind;
        result.similarity = best;
    }
    result.delayMs = delayMs;
    return result;
}

}  // namespace boomBirds::evaluation
