#include "simulation/evaluation/OverlayTrackHistory.hpp"

#include <cmath>
#include <cstddef>

namespace boomBirds::evaluation {

void OverlayTrackHistory::update(double tS, const std::optional<OverlayTrackState>& state) {
    OverlayTrackState effective;
    bool paused = false;
    if (state.has_value()) {
        effective = *state;
    } else {
        paused = true;
        effective.trackStatus = "paused";
    }
    const bool epochChanged = effective.epoch.has_value() != hasEpoch_ ||
                              (effective.epoch.has_value() && *effective.epoch != epoch_);
    if (epochChanged || !hasTime_ || !(0.0 < tS - lastTimeS_ && tS - lastTimeS_ <= 0.25)) {
        paths_.clear();
    }
    const double stateTimeS = effective.hasTime ? effective.tS : tS;
    const bool fresh = std::abs(stateTimeS - tS) < 1.0e-6;
    std::string status = paused ? "paused" : effective.trackStatus;
    if (!fresh) {
        status = "stale";
    }
    const bool acceptTracks = fresh && status != "seed" && status != "imu_only";
    std::vector<OverlayTrackPoint> tracks;
    if (acceptTracks) {
        tracks = effective.tracks;
    }

    std::map<int, std::vector<std::pair<double, double>>> nextPaths;
    for (const auto& point : tracks) {
        std::vector<std::pair<double, double>> tail;
        const auto oldIterator = paths_.find(point.code);
        const bool hasOld = oldIterator != paths_.end();
        if (point.hasPrevious) {
            const std::pair<double, double> previous{point.prevU, point.prevV};
            if (hasOld && !oldIterator->second.empty() && oldIterator->second.back() == previous) {
                tail = oldIterator->second;
            } else {
                tail.push_back(previous);
            }
        } else if (hasOld) {
            tail = oldIterator->second;
        }
        if (tail.size() > 6) {
            tail.erase(tail.begin(), tail.end() - 6);
        }
        tail.emplace_back(point.u, point.v);
        nextPaths[point.code] = std::move(tail);
    }

    lastTimeS_ = tS;
    hasTime_ = true;
    hasEpoch_ = effective.epoch.has_value();
    if (effective.epoch.has_value()) {
        epoch_ = *effective.epoch;
    }
    paths_ = std::move(nextPaths);

    record_.tS = tS;
    record_.epoch = effective.epoch;
    record_.trackStatus = status;
    record_.count = static_cast<int>(tracks.size());
    record_.tracks = std::move(tracks);
    record_.lostTracks = fresh ? effective.lostTracks : std::vector<int>{};
    record_.fresh = effective.fresh && fresh;
}

}  // namespace boomBirds::evaluation
