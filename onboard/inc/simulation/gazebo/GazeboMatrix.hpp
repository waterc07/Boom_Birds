#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "simulation/gazebo/GazeboConfig.hpp"

namespace boomBirds::gazebo {

/// 旧 gazebo_matrix.GEOMETRY：跨组合必须逐项一致的传感器/种子/噪声指纹。
struct MatrixGeometry {
    int width{0};
    int height{0};
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
    double baselineM{0.0};
    double imageRateHz{0.0};
    double imuRateHz{0.0};
    Matrix3 cameraToImuRotation{Matrix3::Identity()};
    Vec3 leftCameraPositionInImuM{Vec3::Zero()};
    std::uint64_t seed{0};
    std::string sensorNoise;

    [[nodiscard]] bool operator==(const MatrixGeometry& other) const;
};

[[nodiscard]] MatrixGeometry makeMatrixGeometry(const SensorRig& rig, std::uint64_t seed, std::string sensorNoise);

/// 旧 EXPECTED：{range_3m, range_5m} x {nominal, gentle} 四组。
struct MatrixCaseKey {
    std::string scene;
    std::string motionProfile;

    [[nodiscard]] bool operator<(const MatrixCaseKey& other) const;
    [[nodiscard]] bool operator==(const MatrixCaseKey& other) const;
};

[[nodiscard]] const std::vector<MatrixCaseKey>& expectedMatrixCases();

/// 从保存的 world 证据识别场景/激励：front_wall pose x 3.2/5.0 m 与运动档幅值/频率（atol=1e-10）。
struct MatrixWorldEvidence {
    double frontWallPoseXM{0.0};
    std::vector<double> motionAmplitudes;
    std::vector<double> motionFrequencies;
};

[[nodiscard]] MatrixCaseKey inferMatrixCaseFromWorld(const MatrixWorldEvidence& world,
                                                    const std::vector<MotionProfile>& profiles);

/// 从旧 sensor_world.sdf 文本提取 front_wall pose 与 boom_birds::SensorMotion 插件参数并识别用例；
/// 供 matrix 在 manifest 缺字段时核验实际世界，不依赖 XML 库。
[[nodiscard]] MatrixCaseKey inferMatrixCaseFromSdf(std::string_view sdfText,
                                                   const std::vector<MotionProfile>& profiles);

/// 单组回放证据（离线 JSON/录制目录字段的 C++ 表示）。
struct MatrixRunEvidence {
    std::string manifestScene;
    std::string manifestMotionProfile;
    std::string worldSdfText;
    std::vector<std::string> selectedInputTopics;
    std::map<std::string, int> processExits;
    bool evaluationPass{false};
    bool visualUpdatesObserved{false};
    bool fingerprintMatches{false};
    bool calibrationMatches{false};
    MatrixGeometry geometry;
    std::string estimatorProfileKey;
    std::string gatesFingerprint;
};

struct MatrixRunResult {
    MatrixCaseKey key;
    bool passCase{false};
    bool truthIsolated{false};
    std::optional<std::string> isolationReason;
    bool exitOk{false};
    bool visualOk{false};
    bool fingerprintOk{false};
    bool calibrationOk{false};
    bool caseMatchesManifest{false};
};

struct MatrixSummary {
    std::string scope{"TEST_ONLY_noiseless_sensor_rig_desktop_replay"};
    std::vector<std::string> errors;
    bool passMatrix{false};
    std::size_t combinations{0};
    std::vector<MatrixRunResult> runs;
};

/// 旧 gazebo_matrix.summarize 的纯 C++ 迁移：核对四组回放证据、真值隔离、指纹与门限一致性。
/// 缺组合/不同配置/算法无视觉更新/回放白名单混入真值话题均不通过。
[[nodiscard]] MatrixSummary summarizeMatrix(const std::vector<MatrixRunEvidence>& runs,
                                            const std::vector<MotionProfile>& motionProfiles);

}  // namespace boomBirds::gazebo
