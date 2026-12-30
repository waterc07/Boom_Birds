#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds {

inline constexpr std::uint32_t kCameraCalibrationSchemaVersion = 1;

enum class CameraSide : std::uint8_t { Left = 0, Right = 1 };
[[nodiscard]] const char* toString(CameraSide side) noexcept;

/// 标定来源。measured 才能用于真实硬件输出；其余只允许 dry-run/仿真/回放/单测，不得当成实测标定。
enum class CalibrationProvenance : std::uint8_t {
    Measured = 0,
    CadDerivedUnverified = 1,
    SimulationConfigured = 2,
};
[[nodiscard]] const char* toString(CalibrationProvenance provenance) noexcept;

/// 标定 YAML 缺失/非法/尺寸或数值不一致/来源不满足门槛时抛出；消息含 file 与 key 路径。
class CameraCalibrationError : public std::runtime_error {
public:
    explicit CameraCalibrationError(const std::string& message) : std::runtime_error(message) {}
};

/// 针孔内参，单位像素，对应标定原图 image_size 尺度（无倾斜项；K[2][2]=1 隐含）。
struct CameraIntrinsics {
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
};

/// 旧 calibration NPZ 的 radtan / ROS CameraInfo 的 plumb_bob：系数顺序 k1, k2, p1, p2[, k3]。
/// 只接受 4 项（k3=0）或 5 项；不包含鱼眼/等距模型（旧实现未使用）。
struct CameraDistortion {
    std::vector<double> coefficients;
};

struct CameraModel {
    std::string frameId;  ///< 光学帧名，例如 cam0 / cam0_rect；非空且左右不同。
    CameraIntrinsics intrinsics;
    CameraDistortion distortion;
};

/// 可选的双目校正参数（OpenCV stereoRectify 输出的 R1/R2/P1/P2）。缺省表示未提供；不得伪造。
struct StereoRectification {
    Matrix3 r1{Matrix3::Identity()};
    Matrix3 r2{Matrix3::Identity()};
    Eigen::Matrix<double, 3, 4> p1{ Eigen::Matrix<double, 3, 4>::Zero() };
    Eigen::Matrix<double, 3, 4> p2{ Eigen::Matrix<double, 3, 4>::Zero() };
};

/// 双目相机标定（YAML）。原图未校正：K/D 是标定原图参数；R1/R2/P1/P2 仅在 rectification 存在时可用。
struct CameraCalibration {
    std::string version;
    /// 保守默认：非 measured，避免未显式标定来源的对象被误当实测。加载器始终显式写入。
    CalibrationProvenance provenance{CalibrationProvenance::SimulationConfigured};
    std::uint32_t imageWidth{0};
    std::uint32_t imageHeight{0};
    CameraModel left;
    CameraModel right;
    double baselineM{0.0};  ///< 物理基线，米；不随分辨率缩放，必须显式提供。
    /// 旧 scaleMatrix 的 offset（0 或 1）：用于倒装/180° 旋转时主点缩放修正；默认 0，YAML 可选。
    double intrinsicsScaleOffset{0.0};
    std::optional<StereoRectification> rectification;

    [[nodiscard]] bool isMeasured() const noexcept { return provenance == CalibrationProvenance::Measured; }
    [[nodiscard]] const CameraModel& model(CameraSide side) const noexcept {
        return side == CameraSide::Left ? left : right;
    }
};

struct CameraCalibrationRequirements {
    /// 真实输出/上机路径必须为 true：要求 provenance=measured；dry-run/仿真/回放/单测可用 false。
    bool requireMeasuredProvenance{false};
};

/// 从文件加载并严格校验相机标定 YAML；文件缺失/非普通文件/语法错误/缺键/未知键/重复键/非法值均抛错。
[[nodiscard]] CameraCalibration loadCameraCalibration(const std::filesystem::path& path,
                                                      const CameraCalibrationRequirements& requirements = {});

/// 从 YAML 文本解析（sourceName 仅用于错误消息）；校验规则与 loadCameraCalibration 相同。
[[nodiscard]] CameraCalibration parseCameraCalibration(const std::string& yamlText, const std::string& sourceName,
                                                       const CameraCalibrationRequirements& requirements = {});

}  // namespace boomBirds
