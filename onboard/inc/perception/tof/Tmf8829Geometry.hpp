#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "common/types/Geometry.hpp"
#include "config/SensorConfig.hpp"

namespace boomBirds {

/// TMF8829 分区几何与光心安装偏移（机体 FLU）。
/// 每区射线以 1 m 前轴深度为基准：x=1，row 0 在上（+z），col 0 在左（+y）；
/// 行/列方向与旧 `rmuc2027_tmf8829.Sensor` 一致：
///   grid = ((zones - 1) / 2 - index) / (zones / 2)
///   ray  = (1, gridCol * tanHalfHorizontal, gridRow * tanHalfVertical)
/// 射线、归一化射线与轴向因子均按 row-major 存储（index = row * zones + col）。
class Tmf8829Geometry {
public:
    /// 由 TMF 配置构造；安装偏移缺省为零。zonesPerSide 仅支持 16/32，其他抛 std::invalid_argument。
    explicit Tmf8829Geometry(const config::TmfConfig& config);

    /// 额外给出光心在机体系 FLU 下的安装偏移（米）；偏移必须有限。
    Tmf8829Geometry(const config::TmfConfig& config, const Vec3& offsetBodyFluM);

    /// 从标定配置读取安装偏移；TofMountConfig.offsetBodyFluM 缺失时抛 std::invalid_argument。
    Tmf8829Geometry(const config::TmfConfig& config, const config::TofMountConfig& mount);

    [[nodiscard]] std::uint8_t zonesPerSide() const { return zonesPerSide_; }
    [[nodiscard]] std::size_t zoneCount() const { return rays_.size(); }
    [[nodiscard]] const config::TmfConfig& config() const { return config_; }
    [[nodiscard]] const Vec3& offsetBodyFluM() const { return offsetBodyFluM_; }

    /// 每区前轴深度 1 m 时的机体 FLU 方向向量（x=1）。
    [[nodiscard]] const std::vector<Vec3>& rays() const { return rays_; }
    /// 每区单位方向向量（斜距方向）；unitRays[i].x() == axialFactor[i]。
    [[nodiscard]] const std::vector<Vec3>& unitRays() const { return unitRays_; }
    /// axialFactor = 1 / |ray|；斜距(米) * axialFactor = 前轴深度(米)。
    [[nodiscard]] const std::vector<double>& axialFactor() const { return axialFactor_; }

    /// 当前分区模式的最大斜距（米）：16 用 maxSlantRange16M，32 用 maxSlantRangeM。
    [[nodiscard]] double maxSlantRangeM() const { return maxSlantRangeM_; }
    /// 水平/垂直半视场角正切（tan(half)）；对角 FOV 由 fovDiagonalDeg 与 aspectRatio 推导。
    [[nodiscard]] double horizontalHalfAngleTan() const { return tanHalfHorizontal_; }
    [[nodiscard]] double verticalHalfAngleTan() const { return tanHalfVertical_; }

    /// row-major 索引辅助；不检查越界。
    [[nodiscard]] std::size_t index(std::size_t row, std::size_t col) const {
        return row * static_cast<std::size_t>(zonesPerSide_) + col;
    }

private:
    config::TmfConfig config_;
    std::uint8_t zonesPerSide_{0};
    Vec3 offsetBodyFluM_{Vec3::Zero()};
    std::vector<Vec3> rays_;
    std::vector<Vec3> unitRays_;
    std::vector<double> axialFactor_;
    double maxSlantRangeM_{0.0};
    double tanHalfHorizontal_{0.0};
    double tanHalfVertical_{0.0};
};

}  // namespace boomBirds
