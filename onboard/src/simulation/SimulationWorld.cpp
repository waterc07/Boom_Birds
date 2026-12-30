#include "simulation/SimulationWorld.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

namespace boomBirds {
namespace {

constexpr double kRayDirectionEpsilon = 1.0e-12;

bool isValidBox(const AxisAlignedBox& box) {
    if (!box.centerEnuM.allFinite() || !box.sizeM.allFinite()) {
        return false;
    }
    return box.sizeM.x() > 0.0 && box.sizeM.y() > 0.0 && box.sizeM.z() > 0.0;
}

}  // namespace

SimulationWorld::SimulationWorld(double groundHeightM, std::vector<AxisAlignedBox> boxes)
    : groundHeightM_(groundHeightM), boxes_(std::move(boxes)) {
    if (!std::isfinite(groundHeightM_)) {
        throw std::invalid_argument("SimulationWorld: groundHeightM must be finite");
    }
    for (std::size_t index = 0; index < boxes_.size(); ++index) {
        if (!isValidBox(boxes_[index])) {
            throw std::invalid_argument("SimulationWorld: boxes[" + std::to_string(index) +
                                        "] center must be finite and size must be finite and positive");
        }
    }
}

double SimulationWorld::traceSlantDistanceMBoxesOnly(const Vec3& originEnuM, const Vec3& unitDirection) const {
    const double infinity = std::numeric_limits<double>::infinity();
    if (!originEnuM.allFinite() || !unitDirection.allFinite()) {
        return infinity;
    }
    const double directionNorm = unitDirection.norm();
    if (!std::isfinite(directionNorm) || !(directionNorm > 0.0)) {
        return infinity;
    }
    // 约定输入为斜距方向单位向量；此处仍显式归一化，保证返回的是米制斜距。
    const Vec3 direction = unitDirection / directionNorm;
    double best = infinity;

    for (const AxisAlignedBox& box : boxes_) {
        const Vec3 half = box.sizeM * 0.5;
        const Vec3 lower = box.centerEnuM - half;
        const Vec3 upper = box.centerEnuM + half;
        double tNear = -infinity;
        double tFar = infinity;
        bool intersects = true;
        for (Eigen::Index axis = 0; axis < 3; ++axis) {
            const double origin = originEnuM[axis];
            const double component = direction[axis];
            if (std::abs(component) < kRayDirectionEpsilon) {
                if (origin < lower[axis] || origin > upper[axis]) {
                    intersects = false;
                    break;
                }
                continue;
            }
            double t0 = (lower[axis] - origin) / component;
            double t1 = (upper[axis] - origin) / component;
            if (t0 > t1) {
                std::swap(t0, t1);
            }
            tNear = std::max(tNear, t0);
            tFar = std::min(tFar, t1);
            if (tNear > tFar) {
                intersects = false;
                break;
            }
        }
        if (!intersects || tFar < 0.0) {
            continue;
        }
        // 起点在盒内（含表面）时 tNear <= 0，按约定返回 0；否则返回进入盒体的斜距。
        const double t = tNear > 0.0 ? tNear : 0.0;
        best = std::min(best, t);
    }
    return best;
}

double SimulationWorld::traceSlantDistanceM(const Vec3& originEnuM, const Vec3& unitDirection) const {
    double best = traceSlantDistanceMBoxesOnly(originEnuM, unitDirection);
    // 地面：仅当射线朝下（方向 z<0）时存在交点；与盒体取最近距离。
    if (!originEnuM.allFinite() || !unitDirection.allFinite()) {
        return best;
    }
    const double directionNorm = unitDirection.norm();
    if (!std::isfinite(directionNorm) || !(directionNorm > 0.0)) {
        return best;
    }
    const Vec3 direction = unitDirection / directionNorm;
    if (direction.z() < 0.0) {
        const double t = (groundHeightM_ - originEnuM.z()) / direction.z();
        if (t >= 0.0 && std::isfinite(t)) {
            best = std::min(best, t);
        }
    }
    return best;
}

bool SimulationWorld::collides(const Vec3& positionEnuM, double bodyRadiusM) const {
    if (!std::isfinite(bodyRadiusM) || bodyRadiusM < 0.0) {
        throw std::invalid_argument("SimulationWorld: bodyRadiusM must be finite and non-negative");
    }
    if (!positionEnuM.allFinite()) {
        // 非有限位置不能证明安全，按碰撞处理。
        return true;
    }
    // 地面：仅严格低于地面算触地，z==ground 视为正常落地/停放，不产生碰撞样本。
    if (positionEnuM.z() < groundHeightM_) {
        return true;
    }
    for (const AxisAlignedBox& box : boxes_) {
        const Vec3 half = box.sizeM * 0.5 + Vec3::Constant(bodyRadiusM);
        const Vec3 lower = box.centerEnuM - half;
        const Vec3 upper = box.centerEnuM + half;
        if (positionEnuM.x() >= lower.x() && positionEnuM.x() <= upper.x() &&
            positionEnuM.y() >= lower.y() && positionEnuM.y() <= upper.y() &&
            positionEnuM.z() >= lower.z() && positionEnuM.z() <= upper.z()) {
            return true;
        }
    }
    return false;
}

}  // namespace boomBirds
