#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "common/types/Geometry.hpp"
#include "common/types/TmfTypes.hpp"

namespace boomBirds::config {

struct TmfConfig {
    std::uint8_t zonesPerSide{32};
    TmfEncoding encoding{TmfEncoding::SlantMillimeters};
    double fovDiagonalDeg{80.0};   ///< 由旧仿真模型参数 80° 对角视场给出；真实器件标定后须更新。
    double aspectRatio{4.0 / 3.0};
    double maxSlantRangeM{2.3};    ///< 32×32 标称；16×16 使用 maxSlantRange16M。
    double maxSlantRange16M{5.0};
};

/// TMF8829 在机体 FLU 下的安装位置与标定版本。未提供标定时拒绝启动，不自动补默认值。
struct TofMountConfig {
    std::optional<Vec3> offsetBodyFluM;
    std::string calibrationVersion;
    std::string provenance;  ///< measured | cad_derived_unverified | simulation_configured
};

struct CameraConfig {
    bool enabled{false};
    std::string frontTopic{"/boom_birds/front_rect"};
    std::string downTopic{"/boom_birds/down_rect"};
    std::string tmfTopic{"/boom_birds/tmf_slant_mm"};
    int captureWidth{640};
    int captureHeight{480};
    int captureRateHz{20};
    std::string devicePath;
    /// 可选：相机标定 YAML（严格 schema，见 perception/camera/README.md）；空串=未配置，保持既有行为、不要求标定。
    std::string calibrationFile;
    /// 可选：ROS Image header.frame_id 为空时用于 CameraFrame 的单一回退光学帧名；空串=不回退（legacy unframed 语义）。
    std::string frameId;
};

enum class OdometrySource { EgoEnu, BodyFlu, OpenVinsImu };

struct OdometryConfig {
    OdometrySource source{OdometrySource::EgoEnu};
    std::string topic{"/boom_birds/vio/odom_ego"};
    std::string worldFrame;
    std::string childFrame;
    // T_I_B 从机体 FLU 到 IMU。原始 VIO 输入必须显式给定，禁止把未知外参当零。
    std::optional<Vec3> bodyOriginInImuM;
    std::optional<Quaternion> bodyToImu;
};

struct SensorConfig {
    TmfConfig tmf;
    TofMountConfig tofMount;
    CameraConfig cameras;
    OdometryConfig odometry;
};

}  // namespace boomBirds::config
