#pragma once

#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"
#include "perception/camera/CameraCalibration.hpp"

namespace boomBirds {

/// 几何参数/投影矩阵/缩放/反投影输入非法，或标定缺少所需的校正参数时抛出。
class CameraGeometryError : public std::runtime_error {
public:
    explicit CameraGeometryError(const std::string& message) : std::runtime_error(message) {}
};

/// 与 ROS sensor_msgs/CameraInfo 对应的无 ROS 依赖 DTO（原始图未校正，R=单位阵；校正后信息可由 rectification 推导）。
struct CameraInfo {
    std::string frameId;
    std::uint32_t width{0};
    std::uint32_t height{0};
    std::string distortionModel{"plumb_bob"};
    CameraIntrinsics intrinsics;  ///< K
    std::vector<double> distortion;  ///< D，原样保留（无量纲，不随分辨率缩放）
    Matrix3 rectification{Matrix3::Identity()};  ///< R
    Eigen::Matrix<double, 3, 4> projection{ Eigen::Matrix<double, 3, 4>::Zero() };  ///< P
};

struct RawCameraInfoResult {
    CameraInfo info;
    double baselineM{0.0};  ///< 物理基线（米），始终不因缩放变化
    double scale{1.0};      ///< 输出尺寸/标定尺寸（宽高比一致）
};

/// 右目投影矩阵基线项：P[0][3] = -fx * baseline_m。fx 为当前分辨率像素量，baseline 为米制物理量。
[[nodiscard]] double stereoBaselineTerm(double fx, double baselineM);

/// 旧 stereo_depth.orientation.scaleMatrix 口径：target/source 必须等比例；只缩放 fx/fy/cx/cy，
/// offset 只能是 0 或 1（旧 180° 旋转链的主点修正：cx += (sx - 1) * offset，cy += (sy - 1) * offset）。
[[nodiscard]] Matrix3 scaleCameraMatrix(const Matrix3& k, std::uint32_t sourceWidth, std::uint32_t sourceHeight,
                                        std::uint32_t targetWidth, std::uint32_t targetHeight,
                                        double intrinsicsScaleOffset = 0.0);

[[nodiscard]] CameraIntrinsics scaleIntrinsics(const CameraIntrinsics& intrinsics, std::uint32_t sourceWidth,
                                               std::uint32_t sourceHeight, std::uint32_t targetWidth,
                                               std::uint32_t targetHeight, double intrinsicsScaleOffset = 0.0);

/// ROI 内参映射：ROI 为原图像素矩形 [roiX, roiX+roiWidth) x [roiY, roiY+roiHeight)，再乘 outputScale。
/// fx' = fx * outputScale；fy' = fy * outputScale；cx' = (cx - roiX) * outputScale；cy' = (cy - roiY) * outputScale。
/// 畸变系数不变（由 CameraDistortion 独立持有）。要求 ROI 在原图内、outputScale>0、缩放后尺寸为整数像素且保持宽高比。
[[nodiscard]] CameraIntrinsics mapIntrinsicsToRoi(const CameraIntrinsics& intrinsics, std::uint32_t sourceWidth,
                                                  std::uint32_t sourceHeight, std::uint32_t roiX, std::uint32_t roiY,
                                                  std::uint32_t roiWidth, std::uint32_t roiHeight,
                                                  double outputScale = 1.0);

/// 严格校验 3x4 投影矩阵（旧 camera_geometry.validateProjectionMatrix 口径），返回 P[0][3]：
/// 12 项有限、fx/fy>0、P[0][1]=P[1][0]=P[1][3]=P[2][3]=0、P[2][2]=1、主点在图像内；
/// 左目 P[0][3] 必须为 0；右目必须给 baselineM 且 |P[0][3] + fx*B| <= tolerancePx。
[[nodiscard]] double validateProjectionMatrix(const Eigen::Matrix<double, 3, 4>& projection, std::uint32_t width,
                                              std::uint32_t height, CameraSide side, double baselineM = 0.0,
                                              double tolerancePx = 1e-3);
[[nodiscard]] bool projectionMatrixValid(const Eigen::Matrix<double, 3, 4>& projection, std::uint32_t width,
                                         std::uint32_t height, CameraSide side, double baselineM = 0.0,
                                         double tolerancePx = 1e-3) noexcept;

/// 由标定推导某目原始（未校正）CameraInfo（旧 stereo_source.rawCameraInfo 行为）：
/// - explicitScale 为空("auto")：按 targetWidth/标定宽度缩放 fx/fy/cx/cy；
/// - explicitScale=1.0：要求目标尺寸与标定 image_size 完全一致，否则拒绝；
/// - 其它显式 scale：必须与 targetWidth/标定宽度相差 <=1e-6；宽高比例必须一致（1e-9）；
/// - 物理基线 baseline_m 不缩放、畸变不缩放、R=单位阵；右目 P[0][3]=-fx_scaled*B，左目为 0。
[[nodiscard]] RawCameraInfoResult makeRawCameraInfo(const CameraCalibration& calibration, CameraSide side,
                                                    const std::string& frameId, std::uint32_t width,
                                                    std::uint32_t height,
                                                    std::optional<double> explicitScale = std::nullopt);

/// 校正系 -> 原图系刚体变换 T_C0_Crect：旋转为 R1 的转置（旧 makeRectTransform 结论），平移为零。
/// 标定未提供 rectification 时抛 CameraGeometryError，不伪造单位/默认校正。
[[nodiscard]] Eigen::Matrix4d makeRectTransform(const CameraCalibration& calibration);

/// 针孔 + radtan/plumb_bob 投影：相机系点（Z>0，米）-> 像素 [u, v]。
/// 非有限点、Z<=0、内参/畸变非法或结果非有限时返回 nullopt（不抛异常、不伪造像素）。
[[nodiscard]] std::optional<Vec2> projectPoint(const CameraModel& camera, const Vec3& pointCamera);

/// 像素 -> 归一化无畸变坐标 (x/z, y/z)：迭代反解 radtan 畸变（与 OpenCV undistortPoints 同模型）。
/// 非有限输入/内参畸变非法/不收敛时返回 nullopt；输出用于射线方向，不乘内参。
[[nodiscard]] std::optional<Vec2> unprojectPixel(const CameraModel& camera, const Vec2& pixel,
                                                 int maxIterations = 20, double epsilon = 1.0e-12);

}  // namespace boomBirds
