#include "perception/camera/CameraGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds {
namespace {

bool finiteAll(const CameraIntrinsics& intrinsics) {
    return std::isfinite(intrinsics.fx) && std::isfinite(intrinsics.fy) && std::isfinite(intrinsics.cx) &&
           std::isfinite(intrinsics.cy);
}

bool validModel(const CameraModel& camera) {
    if (!finiteAll(camera.intrinsics) || camera.intrinsics.fx <= 0.0 || camera.intrinsics.fy <= 0.0) {
        return false;
    }
    const std::size_t count = camera.distortion.coefficients.size();
    if (count != 4 && count != 5) {
        return false;
    }
    for (const double value : camera.distortion.coefficients) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

struct RadtanCoefficients {
    double k1{0.0};
    double k2{0.0};
    double p1{0.0};
    double p2{0.0};
    double k3{0.0};
};

RadtanCoefficients radtanOf(const CameraDistortion& distortion) {
    RadtanCoefficients c;
    c.k1 = distortion.coefficients[0];
    c.k2 = distortion.coefficients[1];
    c.p1 = distortion.coefficients[2];
    c.p2 = distortion.coefficients[3];
    c.k3 = distortion.coefficients.size() >= 5 ? distortion.coefficients[4] : 0.0;
    return c;
}

/// 归一化坐标 (x, y) -> 带 radtan 畸变的归一化坐标 (xd, yd)。
Vec2 distortNormalized(const Vec2& normalized, const RadtanCoefficients& c) {
    const double x = normalized.x();
    const double y = normalized.y();
    const double r2 = x * x + y * y;
    const double radial = 1.0 + c.k1 * r2 + c.k2 * r2 * r2 + c.k3 * r2 * r2 * r2;
    const double xd = x * radial + 2.0 * c.p1 * x * y + c.p2 * (r2 + 2.0 * x * x);
    const double yd = y * radial + c.p1 * (r2 + 2.0 * y * y) + 2.0 * c.p2 * x * y;
    return Vec2{xd, yd};
}

}  // namespace

double stereoBaselineTerm(double fx, double baselineM) {
    if (!std::isfinite(fx) || !std::isfinite(baselineM)) {
        throw CameraGeometryError("fx and baseline_m must be finite");
    }
    if (fx <= 0.0) {
        throw CameraGeometryError("fx must be positive");
    }
    if (baselineM < 0.0) {
        throw CameraGeometryError("physical baseline must be non-negative");
    }
    return -fx * baselineM;
}

Matrix3 scaleCameraMatrix(const Matrix3& k, std::uint32_t sourceWidth, std::uint32_t sourceHeight,
                          std::uint32_t targetWidth, std::uint32_t targetHeight,
                          double intrinsicsScaleOffset) {
    if (sourceWidth == 0 || sourceHeight == 0 || targetWidth == 0 || targetHeight == 0) {
        throw CameraGeometryError("camera dimensions must be positive");
    }
    if (!k.allFinite()) {
        throw CameraGeometryError("camera matrix must contain only finite values");
    }
    if (intrinsicsScaleOffset != 0.0 && intrinsicsScaleOffset != 1.0) {
        throw CameraGeometryError("intrinsics_scale_offset must be 0 or 1");
    }
    const double sx = static_cast<double>(targetWidth) / static_cast<double>(sourceWidth);
    const double sy = static_cast<double>(targetHeight) / static_cast<double>(sourceHeight);
    if (std::abs(sx - sy) > 1e-9) {
        throw CameraGeometryError("camera scaling must preserve aspect ratio");
    }
    Matrix3 result = k;
    result.row(0) *= sx;
    result.row(1) *= sy;
    result(0, 2) += (sx - 1.0) * intrinsicsScaleOffset;
    result(1, 2) += (sy - 1.0) * intrinsicsScaleOffset;
    return result;
}

CameraIntrinsics scaleIntrinsics(const CameraIntrinsics& intrinsics, std::uint32_t sourceWidth,
                                 std::uint32_t sourceHeight, std::uint32_t targetWidth,
                                 std::uint32_t targetHeight, double intrinsicsScaleOffset) {
    if (!finiteAll(intrinsics) || intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0) {
        throw CameraGeometryError("camera intrinsics must be finite with positive fx/fy");
    }
    if (sourceWidth == 0 || sourceHeight == 0 || targetWidth == 0 || targetHeight == 0) {
        throw CameraGeometryError("camera dimensions must be positive");
    }
    if (intrinsicsScaleOffset != 0.0 && intrinsicsScaleOffset != 1.0) {
        throw CameraGeometryError("intrinsics_scale_offset must be 0 or 1");
    }
    const double sx = static_cast<double>(targetWidth) / static_cast<double>(sourceWidth);
    const double sy = static_cast<double>(targetHeight) / static_cast<double>(sourceHeight);
    if (std::abs(sx - sy) > 1e-9) {
        throw CameraGeometryError("camera scaling must preserve aspect ratio");
    }
    CameraIntrinsics result;
    result.fx = intrinsics.fx * sx;
    result.fy = intrinsics.fy * sy;
    result.cx = intrinsics.cx * sx + (sx - 1.0) * intrinsicsScaleOffset;
    result.cy = intrinsics.cy * sy + (sy - 1.0) * intrinsicsScaleOffset;
    if (!finiteAll(result) || result.fx <= 0.0 || result.fy <= 0.0) {
        throw CameraGeometryError("scaled camera intrinsics are not finite/positive");
    }
    return result;
}

CameraIntrinsics mapIntrinsicsToRoi(const CameraIntrinsics& intrinsics, std::uint32_t sourceWidth,
                                    std::uint32_t sourceHeight, std::uint32_t roiX, std::uint32_t roiY,
                                    std::uint32_t roiWidth, std::uint32_t roiHeight, double outputScale) {
    if (!finiteAll(intrinsics) || intrinsics.fx <= 0.0 || intrinsics.fy <= 0.0) {
        throw CameraGeometryError("camera intrinsics must be finite with positive fx/fy");
    }
    if (sourceWidth == 0 || sourceHeight == 0 || roiWidth == 0 || roiHeight == 0) {
        throw CameraGeometryError("source and ROI dimensions must be positive");
    }
    const std::uint64_t right = static_cast<std::uint64_t>(roiX) + roiWidth;
    const std::uint64_t bottom = static_cast<std::uint64_t>(roiY) + roiHeight;
    if (static_cast<std::uint64_t>(roiX) >= sourceWidth || static_cast<std::uint64_t>(roiY) >= sourceHeight ||
        right > sourceWidth || bottom > sourceHeight) {
        throw CameraGeometryError("ROI must lie inside the source image");
    }
    if (!std::isfinite(outputScale) || outputScale <= 0.0) {
        throw CameraGeometryError("output_scale must be finite and positive");
    }
    const double scaledWidth = static_cast<double>(roiWidth) * outputScale;
    const double scaledHeight = static_cast<double>(roiHeight) * outputScale;
    if (scaledWidth > static_cast<double>(std::numeric_limits<std::uint32_t>::max()) ||
        scaledHeight > static_cast<double>(std::numeric_limits<std::uint32_t>::max())) {
        throw CameraGeometryError("scaled ROI dimensions overflow");
    }
    const auto targetWidth = static_cast<std::uint32_t>(std::llround(scaledWidth));
    const auto targetHeight = static_cast<std::uint32_t>(std::llround(scaledHeight));
    if (targetWidth == 0 || targetHeight == 0) {
        throw CameraGeometryError("scaled ROI dimensions must be at least 1 pixel");
    }
    const double sx = static_cast<double>(targetWidth) / static_cast<double>(roiWidth);
    const double sy = static_cast<double>(targetHeight) / static_cast<double>(roiHeight);
    if (std::abs(sx - outputScale) > 1e-9 || std::abs(sy - outputScale) > 1e-9) {
        throw CameraGeometryError("ROI output_scale must produce integer pixel dimensions without aspect distortion");
    }
    CameraIntrinsics result;
    result.fx = intrinsics.fx * sx;
    result.fy = intrinsics.fy * sy;
    result.cx = (intrinsics.cx - static_cast<double>(roiX)) * sx;
    result.cy = (intrinsics.cy - static_cast<double>(roiY)) * sy;
    if (!finiteAll(result) || result.fx <= 0.0 || result.fy <= 0.0) {
        throw CameraGeometryError("ROI-mapped intrinsics are not finite/positive");
    }
    return result;
}

double validateProjectionMatrix(const Eigen::Matrix<double, 3, 4>& projection, std::uint32_t width,
                                std::uint32_t height, CameraSide side, double baselineM, double tolerancePx) {
    for (Eigen::Index row = 0; row < 3; ++row) {
        for (Eigen::Index column = 0; column < 4; ++column) {
            if (!std::isfinite(projection(row, column))) {
                throw CameraGeometryError("projection matrix contains non-finite values");
            }
        }
    }
    if (side != CameraSide::Left && side != CameraSide::Right) {
        throw CameraGeometryError("side must be left or right");
    }
    if (width == 0 || height == 0) {
        throw CameraGeometryError("image dimensions must be positive");
    }
    const double fx = projection(0, 0);
    const double fy = projection(1, 1);
    const double cx = projection(0, 2);
    const double cy = projection(1, 2);
    if (fx <= 0.0 || fy <= 0.0) {
        throw CameraGeometryError("fx/fy must be positive");
    }
    if (projection(0, 1) != 0.0 || projection(1, 0) != 0.0 || projection(1, 3) != 0.0) {
        throw CameraGeometryError("projection matrix must not contain skew or unexpected terms");
    }
    if (projection(2, 3) != 0.0) {
        throw CameraGeometryError("projection matrix P[2][3] must be 0");
    }
    if (projection(2, 2) != 1.0) {
        throw CameraGeometryError("projection matrix P[2][2] must be 1");
    }
    if (cx < 0.0 || cx >= static_cast<double>(width) || cy < 0.0 || cy >= static_cast<double>(height)) {
        throw CameraGeometryError("principal point must lie inside the image");
    }
    if (!std::isfinite(tolerancePx) || tolerancePx < 0.0) {
        throw CameraGeometryError("tolerancePx must be finite and non-negative");
    }
    if (side == CameraSide::Left) {
        if (projection(0, 3) != 0.0) {
            throw CameraGeometryError("left projection matrix must not carry a baseline term (P[0][3] != 0)");
        }
    } else {
        if (!std::isfinite(baselineM)) {
            throw CameraGeometryError("validating a right projection matrix requires a finite physical baseline");
        }
        const double expected = stereoBaselineTerm(fx, baselineM);
        if (std::abs(projection(0, 3) - expected) > tolerancePx) {
            throw CameraGeometryError("right P[0][3] must equal -fx * baseline_m = " + std::to_string(expected) +
                                      ", got " + std::to_string(projection(0, 3)) +
                                      "; baseline is a metric quantity and must not be scaled with resolution");
        }
    }
    return projection(0, 3);
}

bool projectionMatrixValid(const Eigen::Matrix<double, 3, 4>& projection, std::uint32_t width,
                           std::uint32_t height, CameraSide side, double baselineM, double tolerancePx) noexcept {
    try {
        (void)validateProjectionMatrix(projection, width, height, side, baselineM, tolerancePx);
        return true;
    } catch (...) {
        return false;
    }
}

RawCameraInfoResult makeRawCameraInfo(const CameraCalibration& calibration, CameraSide side,
                                      const std::string& frameId, std::uint32_t width, std::uint32_t height,
                                      std::optional<double> explicitScale) {
    if (calibration.imageWidth == 0 || calibration.imageHeight == 0) {
        throw CameraGeometryError("calibration image_size must be positive");
    }
    if (side != CameraSide::Left && side != CameraSide::Right) {
        throw CameraGeometryError("side must be left or right");
    }
    if (frameId.empty()) {
        throw CameraGeometryError("CameraInfo frame_id must not be empty");
    }
    if (width == 0 || height == 0) {
        throw CameraGeometryError("target image dimensions must be positive");
    }
    const double nominal = static_cast<double>(width) / static_cast<double>(calibration.imageWidth);
    double scaleFactor = nominal;
    if (explicitScale.has_value()) {
        scaleFactor = *explicitScale;
        if (!std::isfinite(scaleFactor) || scaleFactor <= 0.0) {
            throw CameraGeometryError("explicit scale must be finite and positive");
        }
        if (std::abs(scaleFactor - 1.0) > 1e-9 && std::abs(nominal - scaleFactor) > 1e-6) {
            throw CameraGeometryError("explicit scale " + std::to_string(scaleFactor) +
                                      " does not match target/calibration width ratio " + std::to_string(nominal));
        }
        if (std::abs(scaleFactor - 1.0) <= 1e-9 &&
            (width != calibration.imageWidth || height != calibration.imageHeight)) {
            throw CameraGeometryError("target size " + std::to_string(width) + "x" + std::to_string(height) +
                                      " does not match calibration image_size " +
                                      std::to_string(calibration.imageWidth) + "x" +
                                      std::to_string(calibration.imageHeight) +
                                      " while scale=1.0; raw intrinsics must not be reused across resolutions");
        }
    }
    const double heightRatio = static_cast<double>(height) / static_cast<double>(calibration.imageHeight);
    if (std::abs(heightRatio - scaleFactor) > 1e-9) {
        throw CameraGeometryError("target dimensions must preserve the calibration aspect ratio");
    }
    const CameraModel& model = calibration.model(side);
    if (!validModel(model)) {
        throw CameraGeometryError("calibration intrinsics/distortion are invalid");
    }
    if (!std::isfinite(calibration.baselineM) || calibration.baselineM < 0.0) {
        throw CameraGeometryError("calibration baseline_m must be finite and non-negative");
    }
    const CameraIntrinsics scaled = scaleIntrinsics(model.intrinsics, calibration.imageWidth, calibration.imageHeight,
                                                    width, height, calibration.intrinsicsScaleOffset);
    const double baselineM = calibration.baselineM;
    const double tx = side == CameraSide::Left ? 0.0 : stereoBaselineTerm(scaled.fx, baselineM);

    CameraInfo info;
    info.frameId = frameId;
    info.width = width;
    info.height = height;
    info.distortionModel = "plumb_bob";
    info.intrinsics = scaled;
    info.distortion = model.distortion.coefficients;
    info.rectification = Matrix3::Identity();
    info.projection = Eigen::Matrix<double, 3, 4>::Zero();
    info.projection(0, 0) = scaled.fx;
    info.projection(0, 2) = scaled.cx;
    info.projection(0, 3) = tx;
    info.projection(1, 1) = scaled.fy;
    info.projection(1, 2) = scaled.cy;
    info.projection(2, 2) = 1.0;
    (void)validateProjectionMatrix(info.projection, width, height, side, baselineM);
    return RawCameraInfoResult{std::move(info), baselineM, scaleFactor};
}

Eigen::Matrix4d makeRectTransform(const CameraCalibration& calibration) {
    if (!calibration.rectification.has_value()) {
        throw CameraGeometryError("calibration has no rectification (R1/P1); refusing to fabricate a rectification transform");
    }
    const StereoRectification& rectification = *calibration.rectification;
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = rectification.r1.transpose();
    transform.block<3, 1>(0, 3).setZero();
    return transform;
}

std::optional<Vec2> projectPoint(const CameraModel& camera, const Vec3& pointCamera) {
    if (!pointCamera.allFinite() || !(pointCamera.z() > 0.0) || !validModel(camera)) {
        return std::nullopt;
    }
    const Vec2 normalized{pointCamera.x() / pointCamera.z(), pointCamera.y() / pointCamera.z()};
    const RadtanCoefficients coefficients = radtanOf(camera.distortion);
    const Vec2 distorted = distortNormalized(normalized, coefficients);
    const Vec2 pixel{camera.intrinsics.fx * distorted.x() + camera.intrinsics.cx,
                     camera.intrinsics.fy * distorted.y() + camera.intrinsics.cy};
    if (!pixel.allFinite()) {
        return std::nullopt;
    }
    return pixel;
}

std::optional<Vec2> unprojectPixel(const CameraModel& camera, const Vec2& pixel, int maxIterations,
                                   double epsilon) {
    if (!pixel.allFinite() || !validModel(camera) || maxIterations <= 0 || !std::isfinite(epsilon) ||
        epsilon < 0.0) {
        return std::nullopt;
    }
    const RadtanCoefficients coefficients = radtanOf(camera.distortion);
    const Vec2 target{(pixel.x() - camera.intrinsics.cx) / camera.intrinsics.fx,
                      (pixel.y() - camera.intrinsics.cy) / camera.intrinsics.fy};
    Vec2 normalized = target;
    bool converged = false;
    for (int iteration = 0; iteration < maxIterations; ++iteration) {
        const double x = normalized.x();
        const double y = normalized.y();
        const double r2 = x * x + y * y;
        const double radial = 1.0 + coefficients.k1 * r2 + coefficients.k2 * r2 * r2 +
                              coefficients.k3 * r2 * r2 * r2;
        if (std::abs(radial) < 1e-12) {
            return std::nullopt;
        }
        const double deltaX = 2.0 * coefficients.p1 * x * y + coefficients.p2 * (r2 + 2.0 * x * x);
        const double deltaY = coefficients.p1 * (r2 + 2.0 * y * y) + 2.0 * coefficients.p2 * x * y;
        const Vec2 next{(target.x() - deltaX) / radial, (target.y() - deltaY) / radial};
        if (!next.allFinite()) {
            return std::nullopt;
        }
        if (std::abs(next.x() - x) <= epsilon && std::abs(next.y() - y) <= epsilon) {
            normalized = next;
            converged = true;
            break;
        }
        normalized = next;
    }
    if (!converged && (std::abs(normalized.x() - target.x()) > epsilon ||
                       std::abs(normalized.y() - target.y()) > epsilon)) {
        // 固定点迭代未收敛时不得返回一个看似可用的射线；交给调用方拒绝该像素。
        const Vec2 distorted = distortNormalized(normalized, coefficients);
        if (std::abs(distorted.x() - target.x()) > 1e-6 || std::abs(distorted.y() - target.y()) > 1e-6) {
            return std::nullopt;
        }
    }
    const Vec2 residual = distortNormalized(normalized, coefficients);
    if (std::abs(residual.x() - target.x()) > 1e-6 || std::abs(residual.y() - target.y()) > 1e-6) {
        return std::nullopt;
    }
    return normalized;
}

}  // namespace boomBirds
