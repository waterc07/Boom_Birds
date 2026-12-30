#include "perception/tof/TmfCapturePose.hpp"

#include <cmath>

namespace boomBirds {

std::optional<NavigationState> tmfCapturePose(std::span<const Sample<NavigationState>> history,
                                              const DataHeader& frame) {
    if (history.empty() || !frame.valid) {
        return std::nullopt;
    }
    const auto& latest = history.back();
    const Sample<NavigationState>* after = nullptr;
    for (auto it = history.rbegin(); it != history.rend(); ++it) {
        const auto& header = it->header;
        const auto& before = it->value;
        if (!header.valid || header.epoch != frame.epoch ||
            header.sourceId != latest.header.sourceId || header.sessionId != latest.header.sessionId ||
            before.frameResetEpoch != latest.value.frameResetEpoch ||
            !isFinite(before.positionEnuM) || !isFinite(before.velocityEnuMps) ||
            !isFinite(before.attitudeBodyFluToWorldEnu) || !std::isfinite(before.yawEnuRad)) {
            return std::nullopt;
        }
        if (header.sampleTime > frame.sampleTime) {
            after = &*it;
            continue;
        }

        NavigationState pose = before;
        pose.header = header;
        if (header.sampleTime == frame.sampleTime) {
            return pose;
        }
        // 与旧 TofInput._at 一致，只允许用相隔不超过 100 ms 的邻帧夹住采样时刻。
        if (!after || after->header.sampleTime <= header.sampleTime) {
            return std::nullopt;
        }
        const auto interval = after->header.sampleTime - header.sampleTime;
        if (interval > milliseconds(100)) {
            return std::nullopt;
        }
        const double part = static_cast<double>((frame.sampleTime - header.sampleTime).count()) /
                            static_cast<double>(interval.count());
        const auto& next = after->value;
        pose.header.sampleTime = frame.sampleTime;
        pose.positionEnuM += part * (next.positionEnuM - before.positionEnuM);
        pose.velocityEnuMps += part * (next.velocityEnuMps - before.velocityEnuMps);
        pose.yawEnuRad = wrapAngleRad(before.yawEnuRad + part * wrapAngleRad(next.yawEnuRad - before.yawEnuRad));
        pose.attitudeBodyFluToWorldEnu = before.attitudeBodyFluToWorldEnu.normalized()
                                             .slerp(part, next.attitudeBodyFluToWorldEnu.normalized())
                                             .normalized();
        return pose;
    }
    return std::nullopt;
}

}  // namespace boomBirds
