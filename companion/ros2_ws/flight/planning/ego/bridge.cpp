#include <path_searching/dyn_a_star.h>
#include <chrono>
#include <mutex>

namespace {
using Clock = std::chrono::steady_clock;
enum Result { invalid = -1, occupied = -2, timeout = -3, no_path = -4, too_small = -5, error = -6 };

struct Search {
  std::timed_mutex mutex;
  GridMap::Ptr grid = std::make_shared<GridMap>();
  AStar planner;

  Search() {
    // EGO centers its pool at the endpoint midpoint and reserves a one-cell rim.
    // Three z layers leave only the plane z=0 available to the search.
    constexpr int side = 2 * GridMap::limit + 1;
    planner.initGridMap(grid, Eigen::Vector3i(side, side, 3));
  }
};
} // namespace

// Row-major blocked[y*n+x], output pairs [x0,y0,...,xN,yN], capacity in points.
extern "C" __attribute__((visibility("default")))
int bb_search(const std::uint8_t *blocked, int n, int sx, int sy, int gx, int gy,
              int *out_xy, int max_points) noexcept try {
  const auto end = Clock::now() + std::chrono::milliseconds(20);
  if (!blocked || !out_xy || max_points < 1 || n < 1 || n > GridMap::limit || !(n & 1))
    return invalid;
  for (int i : {sx, sy, gx, gy})
    if (i < 0 || i >= n)
      return invalid;
  if (blocked[sy * n + sx] || blocked[gy * n + gx])
    return occupied;
  if (sx == gx && sy == gy) {
    out_xy[0] = sx;
    out_xy[1] = sy;
    return 1;
  }

  // Keep the pool across requests. The search and the occupancy grid share one lock.
  static Search search;
  std::unique_lock<std::timed_mutex> guard(search.mutex, end);
  if (!guard)
    return timeout;
  search.grid->load(blocked, n);
  const auto remaining = end - Clock::now();
  if (remaining <= Clock::duration::zero())
    return timeout;
  search.planner.beginBudget(std::chrono::duration<double>(remaining).count());
  if (!search.planner.AstarSearch(1., {double(sx), double(sy), 0.}, {double(gx), double(gy), 0.}))
    return Clock::now() >= end ? timeout : no_path;

  const auto path = search.planner.getPath();
  if (path.empty() || path.size() > static_cast<size_t>(n * n))
    return error;
  if (path.size() > static_cast<size_t>(max_points))
    return too_small;
  int x = sx, y = sy;
  for (size_t i = 0; i < path.size(); ++i) {
    if (search.grid->getInflateOccupancy(path[i]))
      return error;
    const int nx = static_cast<int>(path[i].x()), ny = static_cast<int>(path[i].y());
    const int step = std::max(std::abs(nx - x), std::abs(ny - y));
    if (step != (i ? 1 : 0))
      return error;
    x = nx;
    y = ny;
  }
  if (x != gx || y != gy)
    return error;
  if (Clock::now() >= end)
    return timeout;
  for (size_t i = 0; i < path.size(); ++i) {
    out_xy[2 * i] = static_cast<int>(path[i].x());
    out_xy[2 * i + 1] = static_cast<int>(path[i].y());
  }
  return static_cast<int>(path.size());
} catch (...) {
  return error;
}
