#pragma once

#include <limits>
#include <vector>

#include "common/types/Geometry.hpp"
#include "simulation/SimulationTypes.hpp"

namespace boomBirds {

/// 仅仿真的轴对齐盒体 + 地面几何，用于 TMF 射线求交与碰撞评价。
class SimulationWorld {
public:
    SimulationWorld(double groundHeightM, std::vector<AxisAlignedBox> boxes);

    /// 返回沿单位方向射线的斜距（米）；无交点返回 +inf。相机位于盒内时返回 0。含地面平面。
    [[nodiscard]] double traceSlantDistanceM(const Vec3& originEnuM, const Vec3& unitDirection) const;

    /// 仅对障碍盒体求交（不含地面平面）。仿真 TMF 前向模型使用：近地地面回波在真实器件上的
    /// 处理尚未验证，仿真假设 TMF 只把盒体当作障碍；地面仍用于 QuadrotorPlant 落地与 collision 评价。
    [[nodiscard]] double traceSlantDistanceMBoxesOnly(const Vec3& originEnuM, const Vec3& unitDirection) const;

    [[nodiscard]] double groundHeightM() const { return groundHeightM_; }
    [[nodiscard]] const std::vector<AxisAlignedBox>& boxes() const { return boxes_; }
    [[nodiscard]] bool collides(const Vec3& positionEnuM, double bodyRadiusM = 0.08) const;

private:
    double groundHeightM_{0.0};
    std::vector<AxisAlignedBox> boxes_;
};

}  // namespace boomBirds
