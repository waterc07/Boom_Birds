#include "navigation/mapping/EchoMap.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>

namespace boomBirds::navigation {
namespace {

constexpr double kCellSizeM = kEchoCellSizeM;
constexpr double kSurfaceClearanceM = kStaticSurfaceFilterDistanceM;
constexpr double kAssociationForwardOffsetM = 0.12;
constexpr double kUnconfirmedAssociationGateM = 0.21;
constexpr double kAssociationGateM = 0.40;
constexpr double kHistoryWindowS = 0.70;
constexpr double kSampleWindowS = 0.35;
constexpr double kSparseHistoryPeriodS = 0.05;
constexpr double kSlopeMinBaselineS = 0.25;
constexpr double kVelocityBlend = 0.35;
constexpr double kVelocityMaxMps = 0.60;
constexpr double kResidualMaxM = 0.09;
constexpr double kPredictionCenterHalfExtentM = 0.18;
constexpr double kPredictionPaddingM = 0.045;
constexpr double kPredictionGridStepM = 0.065;
constexpr double kPredictionMotionCap = 0.9;
constexpr double kPredictionMotionBaseS = 0.8;
constexpr double kPredictionSingletonAgeLimitS = 0.15;
constexpr double kMaxConfigCoordinateM = 1.0e7;

/// 旧 limit(value, maximum)：按欧氏范数等比缩放，范数 <= 1e-8 时不做归一化（零向量保持零）。
Vec2 limitMagnitude(const Vec2& value, double maximum) {
    const double norm = std::sqrt(value.squaredNorm());
    const double scale = std::min(1.0, maximum / std::max(1.0e-8, norm));
    return value * scale;
}

/// 分量中位数（旧 np.median(..., axis=0)）：偶数个取中间两数平均。
Vec2 componentMedian(std::vector<Vec2> values) {
    std::vector<double> xs;
    std::vector<double> ys;
    xs.reserve(values.size());
    ys.reserve(values.size());
    for (const Vec2& value : values) {
        xs.push_back(value.x());
        ys.push_back(value.y());
    }
    auto median = [](std::vector<double>& data) {
        const std::size_t middle = data.size() / 2;
        std::nth_element(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(middle), data.end());
        const double upper = data[middle];
        if (data.size() % 2 != 0) {
            return upper;
        }
        const double lower = *std::max_element(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(middle));
        return 0.5 * (lower + upper);
    };
    return Vec2(median(xs), median(ys));
}

void trimSamples(std::vector<EchoTrackSample>& samples, double tSeconds) {
    samples.erase(std::remove_if(samples.begin(), samples.end(),
                                 [tSeconds](const EchoTrackSample& sample) {
                                     return !(tSeconds - sample.stampSeconds < kSampleWindowS);
                                 }),
                  samples.end());
}

void trimHistory(std::vector<EchoHistoryEntry>& history, double tSeconds) {
    history.erase(std::remove_if(history.begin(), history.end(),
                                 [tSeconds](const EchoHistoryEntry& entry) {
                                     return !(tSeconds - entry.stampSeconds < kHistoryWindowS);
                                 }),
                  history.end());
}

void validateConfig(const EchoConfig& config) {
    if (config.maxTracks == 0) throw std::invalid_argument("EchoConfig: maxTracks must be positive");
    if (config.maxCloudPoints == 0) throw std::invalid_argument("EchoConfig: maxCloudPoints must be positive");
    if (config.maxSurfacePoints == 0) throw std::invalid_argument("EchoConfig: maxSurfacePoints must be positive");
    if (config.maxSamplesPerTrack == 0) {
        throw std::invalid_argument("EchoConfig: maxSamplesPerTrack must be positive");
    }
    if (config.maxHistoryPerTrack == 0) {
        throw std::invalid_argument("EchoConfig: maxHistoryPerTrack must be positive");
    }
    if (config.maxPredictedPoints == 0) {
        throw std::invalid_argument("EchoConfig: maxPredictedPoints must be positive");
    }
    if (!std::isfinite(config.maxAbsCoordinateM) || !(config.maxAbsCoordinateM > 0.0) ||
        config.maxAbsCoordinateM > kMaxConfigCoordinateM) {
        throw std::invalid_argument("EchoConfig: maxAbsCoordinateM must be finite and in (0, 1e7]");
    }
}

void validateResolution(EchoGridResolution resolution) {
    if (resolution != EchoGridResolution::Sparse16 && resolution != EchoGridResolution::Dense32) {
        throw std::invalid_argument("EchoMap: resolution must be 16 or 32, got " +
                                    std::to_string(static_cast<int>(resolution)));
    }
}

struct PixelKeyHash {
    std::size_t operator()(const std::pair<std::int64_t, std::int64_t>& key) const noexcept {
        const std::uint64_t a = static_cast<std::uint64_t>(key.first);
        const std::uint64_t b = static_cast<std::uint64_t>(key.second);
        return static_cast<std::size_t>((a * 0x9E3779B97F4A7C15ULL) ^
                                        (b + 0x9E3779B97F4A7C15ULL + (a << 6) + (a >> 2)));
    }
};

}  // namespace

EchoMap::EchoMap(std::vector<Vec2> surfacePointsEnuM, EchoGridResolution resolution, EchoConfig config)
    : resolution_(resolution), config_(config) {
    validateResolution(resolution_);
    validateConfig(config_);
    if (surfacePointsEnuM.size() > config_.maxSurfacePoints) {
        throw std::invalid_argument("EchoMap: surface point count exceeds maxSurfacePoints");
    }
    for (const Vec2& point : surfacePointsEnuM) {
        if (!point.allFinite()) {
            throw std::invalid_argument("EchoMap: surface point must be finite");
        }
        if (std::abs(point.x()) > config_.maxAbsCoordinateM || std::abs(point.y()) > config_.maxAbsCoordinateM) {
            throw std::invalid_argument("EchoMap: surface point out of maxAbsCoordinateM range");
        }
        const auto cellX = static_cast<std::int64_t>(std::floor(point.x() / kSurfaceClearanceM));
        const auto cellY = static_cast<std::int64_t>(std::floor(point.y() / kSurfaceClearanceM));
        surfaceCells_[{cellX, cellY}].push_back(point);
        ++surfacePointCount_;
    }
}

bool EchoMap::isNearStaticSurface(const Vec2& pointEnuM) const {
    if (surfaceCells_.empty()) {
        return false;
    }
    const auto cellX = static_cast<std::int64_t>(std::floor(pointEnuM.x() / kSurfaceClearanceM));
    const auto cellY = static_cast<std::int64_t>(std::floor(pointEnuM.y() / kSurfaceClearanceM));
    const double thresholdSquared = kSurfaceClearanceM * kSurfaceClearanceM;
    // 邻格大小等于过滤距离：距离 <= 0.075 的表面点必在同格或 8 邻格内。
    for (std::int64_t dx = -1; dx <= 1; ++dx) {
        for (std::int64_t dy = -1; dy <= 1; ++dy) {
            const auto it = surfaceCells_.find({cellX + dx, cellY + dy});
            if (it == surfaceCells_.end()) {
                continue;
            }
            for (const Vec2& surface : it->second) {
                const Vec2 offset = pointEnuM - surface;
                if (offset.squaredNorm() <= thresholdSquared) {
                    return true;
                }
            }
        }
    }
    return false;
}

MappingStatus EchoMap::validateQueryTime(double tSeconds,
                                         std::optional<double> observedAfterSeconds) const {
    if (!std::isfinite(tSeconds)) {
        return MappingStatus::failure(MappingError::NonFiniteTime, "query time must be finite");
    }
    if (lastUpdateTimeSeconds_ && tSeconds < *lastUpdateTimeSeconds_) {
        return MappingStatus::failure(MappingError::NonMonotonicTime,
                                      "query time precedes the last accepted update time");
    }
    if (observedAfterSeconds && !std::isfinite(*observedAfterSeconds)) {
        return MappingStatus::failure(MappingError::NonFiniteTime, "observedAfter must be finite");
    }
    return MappingStatus::success();
}

EchoUpdateResult EchoMap::update(const EchoObservation& observation) {
    EchoUpdateResult result;
    auto fail = [&result](MappingError errorCode, std::string why) {
        result.status = MappingStatus::failure(errorCode, std::move(why));
        return result;
    };

    const double t = observation.stampSeconds;
    if (!std::isfinite(t)) {
        return fail(MappingError::NonFiniteTime, "observation stampSeconds must be finite");
    }
    if (lastUpdateTimeSeconds_ && t < *lastUpdateTimeSeconds_) {
        return fail(MappingError::NonMonotonicTime, "observation time precedes the last accepted update");
    }
    if (!observation.sensorPositionEnuM.allFinite()) {
        return fail(MappingError::NonFinitePosition, "sensor position must be finite");
    }
    if (std::abs(observation.sensorPositionEnuM.x()) > config_.maxAbsCoordinateM ||
        std::abs(observation.sensorPositionEnuM.y()) > config_.maxAbsCoordinateM) {
        return fail(MappingError::CoordinateOutOfRange, "sensor position exceeds maxAbsCoordinateM");
    }
    if (observation.cloudEnuM.size() > config_.maxCloudPoints) {
        return fail(MappingError::CapacityExceeded, "cloud point count exceeds maxCloudPoints");
    }
    if (!observation.boundary.empty() && observation.boundary.size() != observation.cloudEnuM.size()) {
        return fail(MappingError::BoundarySizeMismatch, "boundary length must match cloud point count");
    }
    for (const Vec2& point : observation.cloudEnuM) {
        if (!point.allFinite()) {
            return fail(MappingError::NonFiniteCloudPoint, "cloud point must be finite");
        }
        if (std::abs(point.x()) > config_.maxAbsCoordinateM || std::abs(point.y()) > config_.maxAbsCoordinateM) {
            return fail(MappingError::CoordinateOutOfRange, "cloud point exceeds maxAbsCoordinateM");
        }
    }

    result.inputPointCount = observation.cloudEnuM.size();

    // 先按旧规则修剪过期航迹：age < lifetime 才保留，达到生命周期即过期。
    std::vector<TrackState> nextTracks;
    nextTracks.reserve(tracks_.size());
    for (const TrackState& state : tracks_) {
        const double lifetime =
            state.track.confirmed ? kConfirmedTrackLifetimeS : kUnconfirmedTrackLifetimeS;
        if (t - state.track.lastObservationTimeSeconds < lifetime) {
            nextTracks.push_back(state);
        } else {
            ++result.expiredTrackCount;
        }
    }
    std::uint32_t nextTrackId = nextTrackId_;

    if (observation.cloudEnuM.empty()) {
        // 空读数只修剪过期航迹，不清空未过期航迹；遮挡期间继续保留最后观测用于外推。
        tracks_ = std::move(nextTracks);
        lastUpdateTimeSeconds_ = t;
        result.status = MappingStatus::success();
        return result;
    }

    // 静态表面过滤 + 7 cm 栅格去重：同一格多行回波只投一票，边界标志按格 OR。
    std::map<std::pair<std::int64_t, std::int64_t>, bool> cellClipped;
    for (std::size_t i = 0; i < observation.cloudEnuM.size(); ++i) {
        const Vec2& point = observation.cloudEnuM[i];
        if (isNearStaticSurface(point)) {
            ++result.surfaceFilteredCount;
            continue;
        }
        const auto cellX = static_cast<std::int64_t>(std::nearbyint(point.x() / kCellSizeM));
        const auto cellY = static_cast<std::int64_t>(std::nearbyint(point.y() / kCellSizeM));
        const bool clipped = !observation.boundary.empty() && observation.boundary[i] != 0;
        auto inserted = cellClipped.emplace(std::make_pair(cellX, cellY), clipped);
        if (!inserted.second) {
            inserted.first->second = inserted.first->second || clipped;
        }
    }
    result.keptPointCount = observation.cloudEnuM.size() - result.surfaceFilteredCount;
    if (cellClipped.empty()) {
        tracks_ = std::move(nextTracks);
        lastUpdateTimeSeconds_ = t;
        result.status = MappingStatus::success();
        return result;
    }

    const std::size_t cellCount = cellClipped.size();
    result.uniqueCellCount = cellCount;
    std::vector<Vec2> hits;
    std::vector<std::uint8_t> cellBoundary;
    std::vector<std::pair<std::int64_t, std::int64_t>> pixels;
    hits.reserve(cellCount);
    cellBoundary.reserve(cellCount);
    pixels.reserve(cellCount);
    // 旧 np.unique 按 cell (x,y) 升序输出；std::map 迭代顺序一致。
    for (const auto& entry : cellClipped) {
        const Vec2 cellCenter(static_cast<double>(entry.first.first) * kCellSizeM,
                              static_cast<double>(entry.first.second) * kCellSizeM);
        hits.push_back(cellCenter);
        cellBoundary.push_back(entry.second ? 1 : 0);
        const auto pixelX = static_cast<std::int64_t>(
            std::nearbyint((cellCenter.x() - observation.sensorPositionEnuM.x()) / kCellSizeM));
        const auto pixelY = static_cast<std::int64_t>(
            std::nearbyint((cellCenter.y() - observation.sensorPositionEnuM.y()) / kCellSizeM));
        pixels.emplace_back(pixelX, pixelY);
    }

    // 旧实现：cv2.dilate(mask, 3x3) 后 8 邻域连通分量。3x3 膨胀 + 8 连通等价于
    // 原始像素在 Chebyshev 距离 <= 3 下做单链接聚类；坐标平移不改变分组，故不复制 mask 原点偏移。
    std::vector<std::size_t> parent(cellCount);
    std::iota(parent.begin(), parent.end(), std::size_t{0});
    auto findRoot = [&parent](std::size_t index) {
        while (parent[index] != index) {
            parent[index] = parent[parent[index]];
            index = parent[index];
        }
        return index;
    };
    auto unite = [&parent, &findRoot](std::size_t a, std::size_t b) {
        const std::size_t rootA = findRoot(a);
        const std::size_t rootB = findRoot(b);
        if (rootA != rootB) {
            parent[rootB] = rootA;
        }
    };
    std::unordered_map<std::pair<std::int64_t, std::int64_t>, std::size_t, PixelKeyHash> pixelOwners;
    pixelOwners.reserve(cellCount * 2 + 1);
    for (std::size_t i = 0; i < cellCount; ++i) {
        for (std::int64_t dx = -3; dx <= 3; ++dx) {
            for (std::int64_t dy = -3; dy <= 3; ++dy) {
                const auto neighbor = std::make_pair(pixels[i].first + dx, pixels[i].second + dy);
                const auto owner = pixelOwners.find(neighbor);
                if (owner != pixelOwners.end()) {
                    unite(i, owner->second);
                }
            }
        }
        if (pixelOwners.find(pixels[i]) == pixelOwners.end()) {
            pixelOwners.emplace(pixels[i], i);
        }
    }
    std::vector<std::vector<std::size_t>> membersByRoot(cellCount);
    for (std::size_t i = 0; i < cellCount; ++i) {
        membersByRoot[findRoot(i)].push_back(i);
    }
    std::vector<std::vector<std::size_t>> groups;
    groups.reserve(cellCount);
    for (std::vector<std::size_t>& members : membersByRoot) {
        if (!members.empty()) {
            groups.push_back(std::move(members));
        }
    }
    // 旧实现按 cv2.connectedComponents 标签顺序处理簇（与 OpenCV 内部实现相关）。C++ 采用
    // 确定性的“最小 7 cm 栅格字典序”排序；仅多簇同帧时的航迹 ID/竞争顺序可能不同，见 README。
    std::sort(groups.begin(), groups.end(),
              [](const std::vector<std::size_t>& lhs, const std::vector<std::size_t>& rhs) {
                  return lhs.front() < rhs.front();
              });
    result.groupCount = groups.size();

    std::vector<std::uint8_t> used(nextTracks.size(), 0);
    for (const std::vector<std::size_t>& group : groups) {
        std::vector<Vec2> sample;
        sample.reserve(group.size());
        double minX = std::numeric_limits<double>::infinity();
        double maxX = -std::numeric_limits<double>::infinity();
        double minY = std::numeric_limits<double>::infinity();
        double maxY = -std::numeric_limits<double>::infinity();
        bool groupClipped = false;
        for (const std::size_t cellIndex : group) {
            const Vec2& cell = hits[cellIndex];
            sample.push_back(cell);
            minX = std::min(minX, cell.x());
            maxX = std::max(maxX, cell.x());
            minY = std::min(minY, cell.y());
            maxY = std::max(maxY, cell.y());
            groupClipped = groupClipped || cellBoundary[cellIndex] != 0;
        }
        if (sample.size() < 2 && !sparse()) {
            ++result.skippedSingletonGroupCount;
            continue;
        }
        const Vec2 hit(0.5 * (minX + maxX), 0.5 * (minY + maxY));
        const Vec2 direction = hit - observation.sensorPositionEnuM;
        const double directionNorm = std::sqrt(direction.squaredNorm());
        const Vec2 center = hit + (kAssociationForwardOffsetM / std::max(0.01, directionNorm)) * direction;

        std::size_t chosenIndex = 0;
        double chosenDistance = std::numeric_limits<double>::infinity();
        bool candidateFound = false;
        for (std::size_t i = 0; i < nextTracks.size(); ++i) {
            if (used[i] != 0) {
                continue;
            }
            const EchoTrack& existing = nextTracks[i].track;
            const double distance = std::sqrt((existing.centerEnuM - center).squaredNorm());
            if (!existing.confirmed && distance > kUnconfirmedAssociationGateM) {
                continue;
            }
            if (!candidateFound || distance < chosenDistance) {
                candidateFound = true;
                chosenDistance = distance;
                chosenIndex = i;
            }
        }

        if (!candidateFound || chosenDistance > kAssociationGateM) {
            if (nextTracks.size() >= config_.maxTracks) {
                return fail(MappingError::CapacityExceeded, "track count exceeds maxTracks");
            }
            if (nextTrackId == std::numeric_limits<std::uint32_t>::max()) {
                return fail(MappingError::CapacityExceeded, "track id space exhausted");
            }
            ++nextTrackId;
            TrackState state;
            state.track.id = nextTrackId;
            state.track.centerEnuM = center;
            state.track.velocityEnuMps = Vec2::Zero();
            state.track.hitEnuM = hit;
            state.track.lastObservationTimeSeconds = t;
            state.track.observationCount = 0;
            state.track.cellCount = 0;
            state.track.confirmed = !sparse();
            state.track.clipped = false;
            nextTracks.push_back(std::move(state));
            used.push_back(1);
            chosenIndex = nextTracks.size() - 1;
            ++result.createdTrackCount;
        } else {
            used[chosenIndex] = 1;
            ++result.updatedTrackCount;
        }

        TrackState& state = nextTracks[chosenIndex];
        EchoTrack& track = state.track;
        const double dt = t - track.lastObservationTimeSeconds;
        track.hitEnuM = hit;
        track.clipped = groupClipped;
        track.cellCount = static_cast<std::uint32_t>(sample.size());
        if (dt > 0.0) {
            track.confirmed = true;
        }

        if (track.clipped && track.observationCount > 0) {
            // 目标横向出画：保留实际回波，截断的箱面不再参与中心估速；仅按已有速度外推并延长寿命。
            track.centerEnuM += dt * track.velocityEnuMps;
            trimSamples(state.samples, t);
            if (state.samples.size() >= config_.maxSamplesPerTrack) {
                return fail(MappingError::CapacityExceeded, "samples per track exceed maxSamplesPerTrack");
            }
            EchoTrackSample record;
            record.stampSeconds = t;
            record.cellsEnuM = sample;
            record.clipped = true;
            state.samples.push_back(std::move(record));
            track.lastObservationTimeSeconds = t;
            continue;
        }

        trimHistory(state.history, t);
        bool historyAppended = false;
        if (!sparse() || state.history.empty() ||
            (t - state.history.back().stampSeconds) >= kSparseHistoryPeriodS) {
            if (state.history.size() >= config_.maxHistoryPerTrack) {
                return fail(MappingError::CapacityExceeded, "history per track exceeds maxHistoryPerTrack");
            }
            state.history.push_back(EchoHistoryEntry{t, center});
            historyAppended = true;
        }
        if (dt > 0.0) {
            // 旧规则：稀疏模式限速记录 history；只有本次确实追加了历史（history[-1].t == t）才重估速度。
            if (historyAppended) {
                std::vector<Vec2> slopes;
                for (std::size_t i = 0; i < state.history.size(); ++i) {
                    for (std::size_t j = i + 1; j < state.history.size(); ++j) {
                        const double span = state.history[j].stampSeconds - state.history[i].stampSeconds;
                        if (span >= kSlopeMinBaselineS) {
                            slopes.push_back((state.history[j].measurementEnuM -
                                              state.history[i].measurementEnuM) /
                                             span);
                        }
                    }
                }
                if (!slopes.empty()) {
                    const Vec2 measured = componentMedian(std::move(slopes));
                    track.velocityEnuMps = limitMagnitude(
                        (1.0 - kVelocityBlend) * track.velocityEnuMps + kVelocityBlend * measured, kVelocityMaxMps);
                }
            }
            const Vec2 residual = center - track.centerEnuM - dt * track.velocityEnuMps;
            track.centerEnuM =
                track.centerEnuM + dt * track.velocityEnuMps + 0.35 * limitMagnitude(residual, kResidualMaxM);
        }
        track.lastObservationTimeSeconds = t;
        ++track.observationCount;
        trimSamples(state.samples, t);
        if (state.samples.size() >= config_.maxSamplesPerTrack) {
            return fail(MappingError::CapacityExceeded, "samples per track exceed maxSamplesPerTrack");
        }
        EchoTrackSample record;
        record.stampSeconds = t;
        record.cellsEnuM = sample;
        record.clipped = track.clipped;
        state.samples.push_back(std::move(record));
    }

    tracks_ = std::move(nextTracks);
    nextTrackId_ = nextTrackId;
    lastUpdateTimeSeconds_ = t;
    result.status = MappingStatus::success();
    return result;
}

EchoPrediction EchoMap::predict(double tSeconds, std::optional<double> observedAfterSeconds) const {
    EchoPrediction result;
    const MappingStatus queryStatus = validateQueryTime(tSeconds, observedAfterSeconds);
    if (!queryStatus.ok()) {
        result.status = queryStatus;
        return result;
    }
    for (const TrackState& state : tracks_) {
        const EchoTrack& track = state.track;
        if (observedAfterSeconds && track.lastObservationTimeSeconds <= *observedAfterSeconds) {
            continue;
        }
        if (!track.confirmed) {
            continue;
        }
        const double ageSeconds = tSeconds - track.lastObservationTimeSeconds;
        if (ageSeconds < 0.0) {
            continue;
        }
        // 旧实现只在 update 时清理过期航迹；本实现查询时也按 1.6 s 生命周期过滤，避免无新帧时
        // 仍返回已过期障碍（差异见 README）。unconfirmed 航迹本身已被 confirmed 过滤。
        if (ageSeconds >= kConfirmedTrackLifetimeS) {
            continue;
        }
        if (track.observationCount < 2 && ageSeconds > kPredictionSingletonAgeLimitS) {
            continue;
        }
        if (state.samples.empty()) {
            continue;
        }
        double minX = std::numeric_limits<double>::infinity();
        double maxX = -std::numeric_limits<double>::infinity();
        double minY = std::numeric_limits<double>::infinity();
        double maxY = -std::numeric_limits<double>::infinity();
        bool hasCell = false;
        for (const EchoTrackSample& sample : state.samples) {
            for (const Vec2& cell : sample.cellsEnuM) {
                minX = std::min(minX, cell.x());
                maxX = std::max(maxX, cell.x());
                minY = std::min(minY, cell.y());
                maxY = std::max(maxY, cell.y());
                hasCell = true;
            }
        }
        if (!hasCell) {
            continue;
        }
        Vec2 lo(std::min(minX, track.centerEnuM.x() - kPredictionCenterHalfExtentM),
                std::min(minY, track.centerEnuM.y() - kPredictionCenterHalfExtentM));
        Vec2 hi(std::max(maxX, track.centerEnuM.x() + kPredictionCenterHalfExtentM),
                std::max(maxY, track.centerEnuM.y() + kPredictionCenterHalfExtentM));
        const Vec2 velocity =
            track.observationCount >= 3 ? track.velocityEnuMps : Vec2::Zero();
        const double motionFactor =
            std::min(kPredictionMotionCap, ageSeconds + kPredictionMotionBaseS);
        const Vec2 motion = velocity * motionFactor;
        lo += Vec2(std::min(0.0, motion.x()) - kPredictionPaddingM,
                   std::min(0.0, motion.y()) - kPredictionPaddingM);
        hi += Vec2(std::max(0.0, motion.x()) + kPredictionPaddingM,
                   std::max(0.0, motion.y()) + kPredictionPaddingM);
        // 与旧 np.mgrid[lo:hi+.045:.065] 一致：stop 在已加余量的 hi 上再加 .045，长度 ceil((stop-start)/step)。
        const double stopX = hi.x() + kPredictionPaddingM;
        const double stopY = hi.y() + kPredictionPaddingM;
        const double countXDouble = std::ceil((stopX - lo.x()) / kPredictionGridStepM);
        const double countYDouble = std::ceil((stopY - lo.y()) / kPredictionGridStepM);
        if (!std::isfinite(countXDouble) || !std::isfinite(countYDouble) ||
            countXDouble < 0.0 || countYDouble < 0.0) {
            result.status = MappingStatus::failure(MappingError::CapacityExceeded,
                                                   "predicted grid span is not finite");
            result.pointsEnuM.clear();
            return result;
        }
        if (countXDouble == 0.0 || countYDouble == 0.0) {
            continue;
        }
        const double maxPointsAsDouble = static_cast<double>(config_.maxPredictedPoints);
        if (countXDouble > maxPointsAsDouble || countYDouble > maxPointsAsDouble) {
            result.status = MappingStatus::failure(MappingError::CapacityExceeded,
                                                   "predicted obstacle points exceed maxPredictedPoints");
            result.pointsEnuM.clear();
            return result;
        }
        const std::size_t countX = static_cast<std::size_t>(countXDouble);
        const std::size_t countY = static_cast<std::size_t>(countYDouble);
        const std::size_t remaining = config_.maxPredictedPoints - result.pointsEnuM.size();
        if (countY > remaining / countX) {
            result.status = MappingStatus::failure(MappingError::CapacityExceeded,
                                                   "predicted obstacle points exceed maxPredictedPoints");
            result.pointsEnuM.clear();
            return result;
        }
        result.pointsEnuM.reserve(result.pointsEnuM.size() + countX * countY);
        for (std::size_t ix = 0; ix < countX; ++ix) {
            const double x = lo.x() + static_cast<double>(ix) * kPredictionGridStepM;
            for (std::size_t iy = 0; iy < countY; ++iy) {
                const double y = lo.y() + static_cast<double>(iy) * kPredictionGridStepM;
                result.pointsEnuM.push_back(Vec2(x, y));
            }
        }
    }
    result.status = MappingStatus::success();
    return result;
}

EchoTrackQuery EchoMap::trackSnapshots(double tSeconds,
                                       std::optional<double> observedAfterSeconds) const {
    EchoTrackQuery result;
    const MappingStatus queryStatus = validateQueryTime(tSeconds, observedAfterSeconds);
    if (!queryStatus.ok()) {
        result.status = queryStatus;
        return result;
    }
    for (const TrackState& state : tracks_) {
        const EchoTrack& track = state.track;
        if (observedAfterSeconds && track.lastObservationTimeSeconds <= *observedAfterSeconds) {
            continue;
        }
        const double ageSeconds = tSeconds - track.lastObservationTimeSeconds;
        if (ageSeconds < 0.0) {
            continue;
        }
        const double lifetime =
            track.confirmed ? kConfirmedTrackLifetimeS : kUnconfirmedTrackLifetimeS;
        if (ageSeconds >= lifetime) {
            continue;
        }
        EchoTrackSnapshot snapshot;
        snapshot.track = track;
        snapshot.ageSeconds = ageSeconds;
        snapshot.samples = state.samples;
        snapshot.history = state.history;
        result.tracks.push_back(std::move(snapshot));
    }
    result.status = MappingStatus::success();
    return result;
}

void EchoMap::reset() noexcept {
    tracks_.clear();
    nextTrackId_ = 0;
    lastUpdateTimeSeconds_.reset();
}

}  // namespace boomBirds::navigation
