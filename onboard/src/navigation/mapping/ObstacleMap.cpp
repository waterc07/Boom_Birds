#include "navigation/mapping/ObstacleMap.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

namespace boomBirds::navigation {
namespace {

constexpr double kCellSizeM = kEchoCellSizeM;

struct OccupancyAggregate {
    double lastStampSeconds{0.0};
    std::uint32_t trackId{0};
    bool clipped{false};
};

}  // namespace

ObstacleMap::ObstacleMap(std::vector<Vec2> staticSurfaceEnuM, EchoGridResolution resolution,
                         ObstacleMapConfig config)
    : map_(std::move(staticSurfaceEnuM), resolution, config.echo), config_(config) {
    if (config_.maxOccupancyCells == 0) {
        throw std::invalid_argument("ObstacleMapConfig: maxOccupancyCells must be positive");
    }
}

ObstacleUpdateResult ObstacleMap::update(const EchoObservation& observation) {
    return map_.update(observation);
}

ObstacleSnapshotResult ObstacleMap::snapshot(double tSeconds,
                                             std::optional<double> observedAfterSeconds) const {
    ObstacleSnapshotResult result;
    const EchoPrediction prediction = map_.predict(tSeconds, observedAfterSeconds);
    if (!prediction.status.ok()) {
        result.status = prediction.status;
        return result;
    }
    const EchoTrackQuery trackQuery = map_.trackSnapshots(tSeconds, observedAfterSeconds);
    if (!trackQuery.status.ok()) {
        result.status = trackQuery.status;
        return result;
    }

    ObstacleSnapshot snapshot;
    snapshot.timestampSeconds = tSeconds;
    snapshot.obstaclePointsEnuM = prediction.pointsEnuM;
    snapshot.tracks.reserve(trackQuery.tracks.size());
    std::map<std::pair<std::int64_t, std::int64_t>, OccupancyAggregate> occupancyCells;

    for (const EchoTrackSnapshot& trackSnapshot : trackQuery.tracks) {
        const EchoTrack& track = trackSnapshot.track;
        ObstacleTrack obstacle;
        obstacle.id = track.id;
        obstacle.positionEnuM = track.centerEnuM;
        obstacle.velocityEnuMps = track.velocityEnuMps;
        obstacle.hitEnuM = track.hitEnuM;
        obstacle.ageSeconds = trackSnapshot.ageSeconds;
        obstacle.lastObservationTimeSeconds = track.lastObservationTimeSeconds;
        obstacle.observationCount = track.observationCount;
        obstacle.cellCount = track.cellCount;
        obstacle.confirmed = track.confirmed;
        obstacle.clipped = track.clipped;
        snapshot.tracks.push_back(obstacle);

        for (const EchoTrackSample& sample : trackSnapshot.samples) {
            for (const Vec2& cell : sample.cellsEnuM) {
                const auto cellX = static_cast<std::int64_t>(std::nearbyint(cell.x() / kCellSizeM));
                const auto cellY = static_cast<std::int64_t>(std::nearbyint(cell.y() / kCellSizeM));
                const auto key = std::make_pair(cellX, cellY);
                const auto existing = occupancyCells.find(key);
                if (existing == occupancyCells.end()) {
                    if (occupancyCells.size() >= config_.maxOccupancyCells) {
                        result.status = MappingStatus::failure(
                            MappingError::CapacityExceeded,
                            "occupancy cell count exceeds maxOccupancyCells");
                        return result;
                    }
                    occupancyCells.emplace(key, OccupancyAggregate{sample.stampSeconds, track.id, sample.clipped});
                } else {
                    OccupancyAggregate& aggregate = existing->second;
                    if (sample.stampSeconds > aggregate.lastStampSeconds) {
                        aggregate = OccupancyAggregate{sample.stampSeconds, track.id, sample.clipped};
                    } else if (sample.stampSeconds == aggregate.lastStampSeconds) {
                        aggregate.clipped = aggregate.clipped || sample.clipped;
                        aggregate.trackId = std::min(aggregate.trackId, track.id);
                    }
                }
            }
        }
    }

    snapshot.occupancy.reserve(occupancyCells.size());
    for (const auto& entry : occupancyCells) {
        ObstacleGridCell cell;
        cell.cellX = entry.first.first;
        cell.cellY = entry.first.second;
        cell.centerEnuM = Vec2(static_cast<double>(cell.cellX) * kCellSizeM,
                               static_cast<double>(cell.cellY) * kCellSizeM);
        cell.lastObservationTimeSeconds = entry.second.lastStampSeconds;
        cell.trackId = entry.second.trackId;
        cell.clipped = entry.second.clipped;
        snapshot.occupancy.push_back(cell);
    }

    result.status = MappingStatus::success();
    result.snapshot = std::move(snapshot);
    return result;
}

NearestObstacleResult ObstacleMap::nearestObstacle(const Vec2& positionEnuM, double tSeconds,
                                                   std::optional<double> observedAfterSeconds) const {
    NearestObstacleResult result;
    if (!positionEnuM.allFinite()) {
        result.status = MappingStatus::failure(MappingError::NonFinitePosition,
                                               "nearestObstacle: position must be finite");
        return result;
    }
    const EchoPrediction prediction = map_.predict(tSeconds, observedAfterSeconds);
    if (!prediction.status.ok()) {
        result.status = prediction.status;
        return result;
    }
    result.status = MappingStatus::success();
    if (prediction.pointsEnuM.empty()) {
        return result;
    }
    double bestDistance = std::numeric_limits<double>::infinity();
    Vec2 bestPoint = Vec2::Zero();
    for (const Vec2& point : prediction.pointsEnuM) {
        const double distance = std::sqrt((point - positionEnuM).squaredNorm());
        if (distance < bestDistance) {
            bestDistance = distance;
            bestPoint = point;
        }
    }
    result.found = true;
    result.distanceM = bestDistance;
    result.nearestPointEnuM = bestPoint;
    return result;
}

ObstacleSegmentDistanceResult ObstacleMap::nearestObstacleToSegment(
    const Vec2& segmentStartEnuM, const Vec2& segmentEndEnuM, double tSeconds,
    std::optional<double> observedAfterSeconds) const {
    ObstacleSegmentDistanceResult result;
    if (!segmentStartEnuM.allFinite() || !segmentEndEnuM.allFinite()) {
        result.status = MappingStatus::failure(MappingError::NonFinitePosition,
                                               "nearestObstacleToSegment: segment endpoints must be finite");
        return result;
    }
    const EchoPrediction prediction = map_.predict(tSeconds, observedAfterSeconds);
    if (!prediction.status.ok()) {
        result.status = prediction.status;
        return result;
    }
    result.status = MappingStatus::success();
    if (prediction.pointsEnuM.empty()) {
        return result;
    }
    double bestDistance = std::numeric_limits<double>::infinity();
    Vec2 bestPoint = Vec2::Zero();
    for (const Vec2& point : prediction.pointsEnuM) {
        const double distance = distanceToSegment(point, segmentStartEnuM, segmentEndEnuM);
        if (distance < bestDistance) {
            bestDistance = distance;
            bestPoint = point;
        }
    }
    result.found = true;
    result.distanceM = bestDistance;
    result.obstaclePointEnuM = bestPoint;
    return result;
}

}  // namespace boomBirds::navigation
