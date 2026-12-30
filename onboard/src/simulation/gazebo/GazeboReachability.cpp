#include "simulation/gazebo/GazeboReachability.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace boomBirds::gazebo {
namespace {

constexpr double kMaxVoxelCount = 32'000'000.0;
constexpr std::string_view kReachabilityScope =
    "complete raw-cloud voxel geometry; no sensor, dynamics or body-envelope proof";

struct GridGeometry {
    std::array<std::size_t, 3> shape{};
    Vec3 origin{Vec3::Zero()};
};

GridGeometry geometry(const GridSpec& grid) {
    GridGeometry result;
    result.shape = grid.shape();
    result.origin = grid.originM();
    return result;
}

std::size_t linearIndex(const std::array<std::size_t, 3>& shape, std::size_t x, std::size_t y,
                        std::size_t z) {
    return (x * shape[1] + y) * shape[2] + z;
}

struct Index3 {
    long long x{0};
    long long y{0};
    long long z{0};
};

Index3 floorIndex(const Vec3& point, const GridGeometry& geom, double resolution) {
    const Vec3 scaled = (point - geom.origin) / resolution;
    return Index3{static_cast<long long>(std::floor(scaled.x())),
                  static_cast<long long>(std::floor(scaled.y())),
                  static_cast<long long>(std::floor(scaled.z()))};
}

bool inside(const Index3& index, const std::array<std::size_t, 3>& shape) {
    return index.x >= 0 && index.y >= 0 && index.z >= 0 &&
           static_cast<std::size_t>(index.x) < shape[0] &&
           static_cast<std::size_t>(index.y) < shape[1] &&
           static_cast<std::size_t>(index.z) < shape[2];
}

/// 沿单轴做半径 steps 的切比雪夫膨胀（等价 scipy.ndimage.maximum_filter size=2*steps+1, mode=constant）。
/// 将数组视为 [outer, dim, inner]；用滑动窗口计数，避免 O(N*steps) 扫描。
void dilateAxis(std::vector<std::uint8_t>& occupancy, const std::array<std::size_t, 3>& shape,
                std::size_t axis, std::size_t steps) {
    if (steps == 0) {
        return;
    }
    const std::size_t dim = shape[axis];
    const std::size_t inner = axis == 2 ? 1 : (axis == 1 ? shape[2] : shape[1] * shape[2]);
    const std::size_t outer = occupancy.size() / (dim * inner);
    std::vector<std::uint8_t> output(occupancy.size(), 0);
    for (std::size_t outerIndex = 0; outerIndex < outer; ++outerIndex) {
        for (std::size_t innerIndex = 0; innerIndex < inner; ++innerIndex) {
            const auto at = [&](std::size_t position) {
                return (outerIndex * dim + position) * inner + innerIndex;
            };
            std::size_t window = 0;
            std::size_t current = 0;
            const auto add = [&](std::size_t position) {
                window += occupancy[at(position)] != 0 ? 1U : 0U;
            };
            const auto remove = [&](std::size_t position) {
                window -= occupancy[at(position)] != 0 ? 1U : 0U;
            };
            const std::size_t initialEnd = std::min(dim - 1, steps);
            for (std::size_t position = 0; position <= initialEnd; ++position) {
                add(position);
            }
            for (std::size_t position = 0; position < dim; ++position) {
                output[at(position)] = window > 0 ? 1U : 0U;
                current = position;
                if (current >= steps && current - steps < dim) {
                    remove(current - steps);
                }
                const std::size_t next = current + 1 + steps;
                if (next < dim && current + 1 < dim) {
                    add(next);
                }
            }
        }
    }
    occupancy.swap(output);
}

std::size_t freeHeight(const GridSpec& grid, const GridGeometry& geom) {
    std::size_t height = geom.shape[2];
    if (grid.ceilingM > -0.5) {
        const long long raw = static_cast<long long>(
            std::floor((grid.ceilingM - geom.origin.z()) / grid.resolution)) - 1;
        if (raw <= 0 || static_cast<std::size_t>(raw) > geom.shape[2]) {
            throw std::invalid_argument("virtual ceiling is outside the map");
        }
        height = static_cast<std::size_t>(raw);
    }
    return height;
}

std::vector<std::uint8_t> floodFill(const std::vector<std::uint8_t>& inflated,
                                    const std::array<std::size_t, 3>& shape, std::size_t height,
                                    const Index3& start, bool connectivity26) {
    const std::size_t total = inflated.size();
    std::vector<std::uint8_t> visited(total, 0);
    const auto freeCell = [&](std::size_t x, std::size_t y, std::size_t z) {
        return z < height && inflated[linearIndex(shape, x, y, z)] == 0;
    };
    const std::size_t startIndex =
        linearIndex(shape, static_cast<std::size_t>(start.x), static_cast<std::size_t>(start.y),
                    static_cast<std::size_t>(start.z));
    if (!freeCell(static_cast<std::size_t>(start.x), static_cast<std::size_t>(start.y),
                  static_cast<std::size_t>(start.z))) {
        return visited;
    }
    std::vector<std::uint32_t> queue;
    queue.reserve(std::min<std::size_t>(total, 1U << 20U));
    queue.push_back(static_cast<std::uint32_t>(startIndex));
    visited[startIndex] = 1;
    std::size_t head = 0;
    while (head < queue.size()) {
        const std::size_t current = queue[head++];
        const std::size_t z = current % shape[2];
        const std::size_t y = (current / shape[2]) % shape[1];
        const std::size_t x = current / (shape[2] * shape[1]);
        if (connectivity26) {
            for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dz = -1; dz <= 1; ++dz) {
                        if (dx == 0 && dy == 0 && dz == 0) {
                            continue;
                        }
                        const long long nx = static_cast<long long>(x) + dx;
                        const long long ny = static_cast<long long>(y) + dy;
                        const long long nz = static_cast<long long>(z) + dz;
                        if (nx < 0 || ny < 0 || nz < 0 || static_cast<std::size_t>(nx) >= shape[0] ||
                            static_cast<std::size_t>(ny) >= shape[1] ||
                            static_cast<std::size_t>(nz) >= height) {
                            continue;
                        }
                        const std::size_t next = linearIndex(shape, static_cast<std::size_t>(nx),
                                                             static_cast<std::size_t>(ny),
                                                             static_cast<std::size_t>(nz));
                        if (visited[next] == 0 && inflated[next] == 0) {
                            visited[next] = 1;
                            queue.push_back(static_cast<std::uint32_t>(next));
                        }
                    }
                }
            }
        } else {
            constexpr int kOffsets[6][3] = {{1, 0, 0}, {-1, 0, 0}, {0, 1, 0}, {0, -1, 0}, {0, 0, 1}, {0, 0, -1}};
            for (const auto& offset : kOffsets) {
                const long long nx = static_cast<long long>(x) + offset[0];
                const long long ny = static_cast<long long>(y) + offset[1];
                const long long nz = static_cast<long long>(z) + offset[2];
                if (nx < 0 || ny < 0 || nz < 0 || static_cast<std::size_t>(nx) >= shape[0] ||
                    static_cast<std::size_t>(ny) >= shape[1] || static_cast<std::size_t>(nz) >= height) {
                    continue;
                }
                const std::size_t next = linearIndex(shape, static_cast<std::size_t>(nx),
                                                     static_cast<std::size_t>(ny),
                                                     static_cast<std::size_t>(nz));
                if (visited[next] == 0 && inflated[next] == 0) {
                    visited[next] = 1;
                    queue.push_back(static_cast<std::uint32_t>(next));
                }
            }
        }
    }
    return visited;
}

}  // namespace

std::array<std::size_t, 3> GridSpec::shape() const {
    validate();
    return {static_cast<std::size_t>(std::ceil(sizeM.x() / resolution)),
            static_cast<std::size_t>(std::ceil(sizeM.y() / resolution)),
            static_cast<std::size_t>(std::ceil(sizeM.z() / resolution))};
}

Vec3 GridSpec::originM() const {
    return Vec3{-sizeM.x() / 2.0, -sizeM.y() / 2.0, groundHeightM};
}

void GridSpec::validate() const {
    const std::array<double, 9> values{resolution, sizeM.x(), sizeM.y(), sizeM.z(), groundHeightM, inflationM,
                                       ceilingM, 0.0, 0.0};
    for (const double value : values) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("non-finite grid parameter");
        }
    }
    if (!(resolution > 0.0) || !(sizeM.x() > 0.0) || !(sizeM.y() > 0.0) || !(sizeM.z() > 0.0) ||
        inflationM < 0.0) {
        throw std::invalid_argument("invalid map dimensions or inflation");
    }
    const long double voxelCount = std::ceil(static_cast<long double>(sizeM.x()) / resolution) *
                                   std::ceil(static_cast<long double>(sizeM.y()) / resolution) *
                                   std::ceil(static_cast<long double>(sizeM.z()) / resolution);
    if (voxelCount <= 0.0L || voxelCount > static_cast<long double>(kMaxVoxelCount)) {
        throw std::invalid_argument("reference map exceeds 32 million voxels");
    }
    const std::array<std::size_t, 3> dims{
        static_cast<std::size_t>(std::ceil(sizeM.x() / resolution)),
        static_cast<std::size_t>(std::ceil(sizeM.y() / resolution)),
        static_cast<std::size_t>(std::ceil(sizeM.z() / resolution))};
    for (const std::size_t dim : dims) {
        if (dim == 0) {
            throw std::invalid_argument("grid dimension must be positive");
        }
    }
    // 顶棚校验与旧实现一致：height = floor((ceiling - origin.z)/resolution) - 1，必须落在 (0, shape.z]。
    if (ceilingM > -0.5) {
        const long long raw = static_cast<long long>(std::floor((ceilingM - groundHeightM) / resolution)) - 1;
        if (raw <= 0 || static_cast<std::size_t>(raw) > dims[2]) {
            throw std::invalid_argument("virtual ceiling is outside the map");
        }
    }
}

std::string_view toString(ReachabilityVerdict verdict) {
    switch (verdict) {
        case ReachabilityVerdict::Reachable: return "REACHABLE";
        case ReachabilityVerdict::CornerOnly: return "CORNER_ONLY";
        case ReachabilityVerdict::Disconnected: return "DISCONNECTED";
        case ReachabilityVerdict::StartOccupied: return "START_OCCUPIED";
        case ReachabilityVerdict::GoalOccupied: return "GOAL_OCCUPIED";
    }
    return "UNKNOWN";
}

ReachabilityResult checkReachability(const std::vector<Vec3>& cloudPoints, const Vec3& startM, const Vec3& goalM,
                                     const GridSpec& grid, double toleranceM) {
    const GridGeometry geom = geometry(grid);
    if (cloudPoints.empty()) {
        throw std::invalid_argument("scene point cloud must be non-empty, finite Nx3");
    }
    for (const Vec3& point : cloudPoints) {
        if (!point.allFinite()) {
            throw std::invalid_argument("scene point cloud must be non-empty, finite Nx3");
        }
    }
    if (!startM.allFinite() || !goalM.allFinite()) {
        throw std::invalid_argument("invalid start/goal");
    }
    if (!std::isfinite(toleranceM) || toleranceM < 0.0) {
        throw std::invalid_argument("invalid goal tolerance");
    }
    const Index3 start = floorIndex(startM, geom, grid.resolution);
    const Index3 goal = floorIndex(goalM, geom, grid.resolution);
    if (!inside(start, geom.shape) || !inside(goal, geom.shape)) {
        throw std::invalid_argument("start or goal is outside the map");
    }
    const std::size_t total = geom.shape[0] * geom.shape[1] * geom.shape[2];
    std::vector<std::uint8_t> occupancy(total, 0);
    std::size_t pointsInside = 0;
    for (const Vec3& point : cloudPoints) {
        const Index3 index = floorIndex(point, geom, grid.resolution);
        if (!inside(index, geom.shape)) {
            continue;
        }
        ++pointsInside;
        occupancy[linearIndex(geom.shape, static_cast<std::size_t>(index.x),
                              static_cast<std::size_t>(index.y), static_cast<std::size_t>(index.z))] = 1;
    }
    const std::size_t steps = static_cast<std::size_t>(std::ceil(grid.inflationM / grid.resolution));
    for (std::size_t axis = 0; axis < 3; ++axis) {
        dilateAxis(occupancy, geom.shape, axis, steps);
    }
    const std::size_t height = freeHeight(grid, geom);
    ReachabilityResult result;
    result.startM = startM;
    result.goalM = goalM;
    result.grid = grid;
    result.pointCount = cloudPoints.size();
    result.pointsInsideMap = pointsInside;
    result.goalToleranceM = toleranceM;
    result.scope = std::string(kReachabilityScope);
    const auto pointFree = [&](const Index3& index) {
        return index.z >= 0 && static_cast<std::size_t>(index.z) < height &&
               occupancy[linearIndex(geom.shape, static_cast<std::size_t>(index.x),
                                     static_cast<std::size_t>(index.y), static_cast<std::size_t>(index.z))] == 0;
    };
    result.startFree = pointFree(start);
    result.goalFree = pointFree(goal);
    if (!result.startFree) {
        result.verdict = ReachabilityVerdict::StartOccupied;
        return result;
    }
    if (!result.goalFree) {
        result.verdict = ReachabilityVerdict::GoalOccupied;
        return result;
    }
    const std::vector<std::uint8_t> visited6 = floodFill(occupancy, geom.shape, height, start, false);
    const std::vector<std::uint8_t> visited26 = floodFill(occupancy, geom.shape, height, start, true);
    const std::size_t goalIndex = linearIndex(geom.shape, static_cast<std::size_t>(goal.x),
                                              static_cast<std::size_t>(goal.y), static_cast<std::size_t>(goal.z));
    result.reachable6 = visited6[goalIndex] != 0;
    result.reachable26 = visited26[goalIndex] != 0;
    // 容差球按体素中心到目标点的盒距离筛选；与旧 bisect 网格边界处理一致。
    std::array<long long, 3> lo{};
    std::array<long long, 3> hi{};
    const std::array<std::size_t, 3> freeShape{geom.shape[0], geom.shape[1], height};
    for (std::size_t axis = 0; axis < 3; ++axis) {
        Vec3 lowPoint = goalM;
        Vec3 highPoint = goalM;
        lowPoint[static_cast<Eigen::Index>(axis)] -= toleranceM;
        highPoint[static_cast<Eigen::Index>(axis)] += toleranceM;
        const Index3 lowIndex = floorIndex(lowPoint, geom, grid.resolution);
        const Index3 highIndex = floorIndex(highPoint, geom, grid.resolution);
        const long long lowRaw = (axis == 0 ? lowIndex.x : axis == 1 ? lowIndex.y : lowIndex.z);
        const long long highRaw = (axis == 0 ? highIndex.x : axis == 1 ? highIndex.y : highIndex.z);
        lo[axis] = std::max(0LL, lowRaw - 1);
        hi[axis] = std::min(static_cast<long long>(freeShape[axis]) - 1, highRaw + 1);
    }
    bool tolerance6 = false;
    bool tolerance26 = false;
    if (lo[0] <= hi[0] && lo[1] <= hi[1] && lo[2] <= hi[2]) {
        for (long long x = lo[0]; x <= hi[0]; ++x) {
            for (long long y = lo[1]; y <= hi[1]; ++y) {
                for (long long z = lo[2]; z <= hi[2]; ++z) {
                    const Vec3 center{geom.origin.x() + (static_cast<double>(x) + 0.5) * grid.resolution,
                                      geom.origin.y() + (static_cast<double>(y) + 0.5) * grid.resolution,
                                      geom.origin.z() + (static_cast<double>(z) + 0.5) * grid.resolution};
                    Vec3 outside = (center - goalM).cwiseAbs() - Vec3::Constant(grid.resolution / 2.0);
                    const Vec3 clamped(std::max(outside.x(), 0.0), std::max(outside.y(), 0.0),
                                       std::max(outside.z(), 0.0));
                    if (clamped.norm() > toleranceM) {
                        continue;
                    }
                    const std::size_t cellIndex = linearIndex(geom.shape, static_cast<std::size_t>(x),
                                                              static_cast<std::size_t>(y),
                                                              static_cast<std::size_t>(z));
                    if (visited6[cellIndex] != 0) {
                        tolerance6 = true;
                    }
                    if (visited26[cellIndex] != 0) {
                        tolerance26 = true;
                    }
                }
            }
        }
    }
    result.toleranceReachable6 = tolerance6;
    result.toleranceReachable26 = tolerance26;
    if (*result.reachable6) {
        result.verdict = ReachabilityVerdict::Reachable;
    } else if (*result.reachable26) {
        result.verdict = ReachabilityVerdict::CornerOnly;
    } else {
        result.verdict = ReachabilityVerdict::Disconnected;
    }
    return result;
}

}  // namespace boomBirds::gazebo
