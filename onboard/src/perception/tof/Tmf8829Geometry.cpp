#include "perception/tof/Tmf8829Geometry.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace boomBirds {
namespace {

constexpr double kDegreesToRadians = kPi / 180.0;

Vec3 requireMountOffset(const config::TofMountConfig& mount) {
    if (!mount.offsetBodyFluM.has_value()) {
        throw std::invalid_argument("Tmf8829Geometry: tof mount offsetBodyFluM is required");
    }
    return *mount.offsetBodyFluM;
}

}  // namespace

Tmf8829Geometry::Tmf8829Geometry(const config::TmfConfig& config)
    : Tmf8829Geometry(config, Vec3::Zero()) {}

Tmf8829Geometry::Tmf8829Geometry(const config::TmfConfig& config, const config::TofMountConfig& mount)
    : Tmf8829Geometry(config, requireMountOffset(mount)) {}

Tmf8829Geometry::Tmf8829Geometry(const config::TmfConfig& config, const Vec3& offsetBodyFluM)
    : config_(config), zonesPerSide_(config.zonesPerSide), offsetBodyFluM_(offsetBodyFluM) {
    if (zonesPerSide_ != 16 && zonesPerSide_ != 32) {
        throw std::invalid_argument("Tmf8829Geometry: zonesPerSide must be 16 or 32, got " +
                                    std::to_string(static_cast<int>(zonesPerSide_)));
    }
    if (!std::isfinite(config_.fovDiagonalDeg) || !(config_.fovDiagonalDeg > 0.0) ||
        !(config_.fovDiagonalDeg < 180.0)) {
        throw std::invalid_argument("Tmf8829Geometry: fovDiagonalDeg must be finite and in (0, 180)");
    }
    if (!std::isfinite(config_.aspectRatio) || !(config_.aspectRatio > 0.0)) {
        throw std::invalid_argument("Tmf8829Geometry: aspectRatio must be finite and positive");
    }
    if (!std::isfinite(config_.maxSlantRangeM) || !(config_.maxSlantRangeM > 0.0)) {
        throw std::invalid_argument("Tmf8829Geometry: maxSlantRangeM must be finite and positive");
    }
    if (!std::isfinite(config_.maxSlantRange16M) || !(config_.maxSlantRange16M > 0.0)) {
        throw std::invalid_argument("Tmf8829Geometry: maxSlantRange16M must be finite and positive");
    }
    if (!offsetBodyFluM_.allFinite()) {
        throw std::invalid_argument("Tmf8829Geometry: offsetBodyFluM must be finite");
    }

    // 对角 FOV 与宽高比：tanHalfH / tanHalfV = aspectRatio，
    // 且 tanHalfH^2 + tanHalfV^2 = tanHalfDiagonal^2（旧 80 deg / 4:3 即 0.8/0.6 * tan(40 deg)）。
    const double tanHalfDiagonal = std::tan(0.5 * config_.fovDiagonalDeg * kDegreesToRadians);
    const double aspect = config_.aspectRatio;
    const double scale = tanHalfDiagonal / std::sqrt(1.0 + aspect * aspect);
    tanHalfHorizontal_ = aspect * scale;
    tanHalfVertical_ = scale;
    if (!std::isfinite(tanHalfHorizontal_) || !std::isfinite(tanHalfVertical_)) {
        throw std::invalid_argument("Tmf8829Geometry: derived field of view is not finite");
    }

    maxSlantRangeM_ = zonesPerSide_ == 16 ? config_.maxSlantRange16M : config_.maxSlantRangeM;

    const std::size_t n = static_cast<std::size_t>(zonesPerSide_);
    const std::size_t count = n * n;
    rays_.reserve(count);
    unitRays_.reserve(count);
    axialFactor_.reserve(count);
    for (std::size_t row = 0; row < n; ++row) {
        const double gridRow =
            (static_cast<double>(n - 1) - 2.0 * static_cast<double>(row)) / static_cast<double>(n);
        for (std::size_t col = 0; col < n; ++col) {
            const double gridCol =
                (static_cast<double>(n - 1) - 2.0 * static_cast<double>(col)) / static_cast<double>(n);
            const Vec3 ray{1.0, gridCol * tanHalfHorizontal_, gridRow * tanHalfVertical_};
            const double length = ray.norm();
            rays_.push_back(ray);
            unitRays_.push_back(ray / length);
            axialFactor_.push_back(1.0 / length);
        }
    }
}

}  // namespace boomBirds
