#include "navigation/planning/EgoDetour.hpp"

#include <dlfcn.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>

namespace boomBirds::navigation {
namespace {

// 与 rmuc2027_avoid.LocalSearch 共用栅格分辨率、遮挡距离和搜索范围。
constexpr int SIDE = 101;
constexpr int CENTER = SIDE / 2;
constexpr double STEP_M = 0.07;
constexpr double HORIZON_M = 3.32;
using Grid = std::array<std::uint8_t, SIDE * SIDE>;
using Search = int (*)(const std::uint8_t*, int, int, int, int, int, int*, int) noexcept;

void inflate(Grid& grid, int x, int y, int radius) {
    for (int dy = -radius; dy <= radius; ++dy) {
        if (y + dy < 0 || y + dy >= SIDE) {
            continue;
        }
        const int width = static_cast<int>(std::lround(std::sqrt(radius * radius - dy * dy)));
        for (int column = std::max(0, x - width); column <= std::min(SIDE - 1, x + width); ++column) {
            grid[(y + dy) * SIDE + column] = 1;
        }
    }
}

bool clearSegment(const Grid& inner, const Vec2& from, const Vec2& to) {
    const int samples = std::max(1, static_cast<int>(std::ceil(4 * (to - from).norm())));
    for (int i = 0; i <= samples; ++i) {
        const Vec2 point = from + (to - from) * (static_cast<double>(i) / samples);
        if (inner[std::lround(point.y()) * SIDE + std::lround(point.x())]) {
            return false;
        }
    }
    return true;
}

DetourPlanResult plan(Search search, const DetourRequest& request) {
    const Vec2 delta = request.goal - request.start;
    const double distance = delta.norm();
    if (!std::isfinite(distance) || !std::isfinite(request.targetZ) || distance < 0.45 || request.cloud.empty()) {
        return {DetourPlanStatus::NoPath, {}, "ego_invalid_request"};
    }
    const Vec2 direction = delta / distance;
    const Vec2 origin = Vec2::Constant(CENTER);
    const Vec2 end = origin + direction * (std::min(distance, HORIZON_M) / STEP_M);
    Grid occupied{}, inner{}, outer{};
    for (const Vec2& echo : request.cloud) {
        if (!echo.allFinite()) {
            return {DetourPlanStatus::NoPath, {}, "ego_invalid_echo"};
        }
        // 单面回波看不见物体背面，沿原航向保留遮挡区。
        for (double depth = 0; depth < 0.55; depth += STEP_M) {
            const Vec2 p = origin + (echo - request.start + depth * direction) / STEP_M;
            if (!p.allFinite() || p.minCoeff() <= -0.5 || p.maxCoeff() >= SIDE - 0.5) {
                continue;
            }
            const int x = static_cast<int>(std::lround(p.x()));
            const int y = static_cast<int>(std::lround(p.y()));
            if (!occupied[y * SIDE + x]) {
                occupied[y * SIDE + x] = 1;
                inflate(inner, x, y, 4);
                inflate(outer, x, y, 6);
            }
        }
    }
    const int gx = static_cast<int>(std::lround(end.x()));
    const int gy = static_cast<int>(std::lround(end.y()));
    std::array<int, SIDE * SIDE * 2> xy{};
    const int count = search(outer.data(), SIDE, CENTER, CENTER, gx, gy, xy.data(), SIDE * SIDE);
    if (count < 2 || count > SIDE * SIDE) {
        return {DetourPlanStatus::NoPath, {}, count == -3 ? "ego_timeout" : "ego_no_path"};
    }
    const auto cell = [&](int i) { return Vec2(xy[2 * i], xy[2 * i + 1]); };
    if (cell(0) != origin || cell(count - 1) != Vec2(gx, gy)) {
        return {DetourPlanStatus::NoPath, {}, "ego_wrong_endpoint"};
    }
    for (int i = 1; i < count; ++i) {
        const Vec2 point = cell(i);
        if (point.minCoeff() < 0 || point.maxCoeff() >= SIDE ||
            (point - cell(i - 1)).cwiseAbs().maxCoeff() != 1) {
            return {DetourPlanStatus::NoPath, {}, "ego_invalid_path"};
        }
    }
    // 搜索多膨胀两格。简化时逐段检查内圈，末段检查连续坐标的真实终点。
    std::vector<Vec2> path;
    for (int i = 0; i < count - 1;) {
        int next = count - 1;
        while (next > i && !clearSegment(inner, cell(i), next == count - 1 ? end : cell(next))) {
            --next;
        }
        if (next == i) {
            return {DetourPlanStatus::NoPath, {}, "ego_blocked_segment"};
        }
        if (next < count - 1 || distance > HORIZON_M) {
            path.push_back(request.start + ((next == count - 1 ? end : cell(next)) - origin) * STEP_M);
        }
        i = next;
    }
    if (path.empty() || path.size() > 8) {
        return {DetourPlanStatus::NoPath, {}, "ego_no_bypass"};
    }
    return {DetourPlanStatus::Ready, std::move(path), "ego"};
}

}  // namespace

DetourPlanner loadEgoDetourPlanner(const std::string& libraryPath) {
    if (!std::filesystem::path(libraryPath).is_absolute()) {
        throw std::invalid_argument("EGO library path must be absolute");
    }
    void* handle = dlopen(libraryPath.c_str(), RTLD_NOW | RTLD_LOCAL);
    if (!handle) {
        throw std::runtime_error(dlerror());
    }
    std::shared_ptr<void> library(handle, [](void* value) { dlclose(value); });
    auto search = reinterpret_cast<Search>(dlsym(handle, "bb_search"));
    if (!search) {
        throw std::runtime_error("missing EGO symbol bb_search");
    }
    // 桥在第一次搜索时分配节点池。单独预热，避免首次分配占用首个航段的搜索预算。
    Grid empty{};
    int warmup[4]{};
    const auto check = [&] { return search(empty.data(), SIDE, CENTER, CENTER, CENTER + 1, CENTER, warmup, 2); };
    const int initial = check();
    if ((initial == -3 ? check() : initial) != 2) {
        throw std::runtime_error("EGO bridge failed adjacent-cell self-check");
    }
    return [library, search](const DetourRequest& request) { return plan(search, request); };
}

}  // namespace boomBirds::navigation
