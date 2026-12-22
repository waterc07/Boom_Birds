#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>

// Isolated 2D occupancy slice for dyn_a_star.cpp. The caller inflates obstacles.
class GridMap {
public:
  using Ptr = std::shared_ptr<GridMap>;
  static constexpr int limit = 101;

  void load(const std::uint8_t *src, int n) {
    n_ = n;
    std::copy_n(src, n * n, cells_.begin());
  }

  bool isInMap(const Eigen::Vector3d &p) const {
    return p.z() == 0. && p.x() >= 0. && p.y() >= 0. && p.x() < n_ && p.y() < n_;
  }

  bool getInflateOccupancy(const Eigen::Vector3d &p) const {
    // Odd endpoint sums shift EGO's centered grid by +0.5 on that axis.
    return !isInMap(p) || cells_[static_cast<int>(p.y()) * n_ + static_cast<int>(p.x())] != 0;
  }

  void logOccupancyDiagnostic(const Eigen::Vector3d &, const char *) const {}

private:
  int n_ = 0;
  std::array<std::uint8_t, limit * limit> cells_{};
};
