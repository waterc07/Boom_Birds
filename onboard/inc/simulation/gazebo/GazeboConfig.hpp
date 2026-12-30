#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds::gazebo {

/// Gazebo 场景/传感器/机体 YAML 的加载或校验错误。message 包含来源文件与出错键。
class GazeboConfigError : public std::runtime_error {
public:
    explicit GazeboConfigError(const std::string& message) : std::runtime_error(message) {}
};

/// 旧 gazebo_capture.py 的真值话题：仅评价侧可读，禁止进入回放白名单或业务输入。
inline constexpr std::string_view kTruthOdometryTopic = "/gazebo/evaluation/odometry";
inline constexpr std::string_view kTruthDepthTopic = "/gazebo/evaluation/depth";

/// 相机内参与图像尺寸。光学系 x 右 / y 下 / z 前；像素坐标原点在图像左上角。
struct CameraIntrinsics {
    int width{640};
    int height{480};
    double fx{420.0};
    double fy{420.0};
    double cx{319.5};
    double cy{239.5};
};

/// 传感器基准 rig 契约（旧 gazebo_fixture.py 常量）。
/// leftCameraPositionFluM 为左目光心在机体系 FLU 的位置；右目相对左目仅 y 轴相差 baseline。
struct SensorRig {
    CameraIntrinsics camera;
    double baselineM{0.0676718};
    Matrix3 cameraToImuRotation{(Matrix3() << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0).finished()};
    Vec3 leftCameraPositionFluM{0.1, 0.0338359, 0.0};
    double imageRateHz{20.0};
    double depthRateHz{10.0};
    double cameraClipNearM{0.1};
    double cameraClipFarM{15.0};
    double imuRateHz{200.0};
    double gravityMps2{9.81};
    double realTimeFactorTarget{0.2};
    std::string imuConvention;
    std::string groundTruthRole;
};

/// 六个分量依次为世界系线速度（m/s）与机体系角速度（rad/s）的幅值/频率。
struct MotionProfile {
    std::string name;
    std::array<double, 6> amplitudes{};
    std::array<double, 6> frequencies{1.0, 1.0, 1.0, 1.0, 1.0, 1.0};
};

struct MotionContract {
    double startS{5.0};
    double stopS{40.0};
    double rampS{2.0};
    std::vector<MotionProfile> profiles;
};

/// 旧 gazebo_replay.GATES：sensor_rig 采集/回放验收门限。仅用于离线/仿真评估。
struct SensorGates {
    double imageRateMinHz{19.0};
    double imuRateMinHz{195.0};
    double initMaxS{15.0};
    std::size_t poseMinCount{300};
    double poseCoverageMin{0.90};
    double positionRmseMaxM{0.15};
    double endpointErrorMaxM{0.20};
    double orientationP95MaxDeg{5.0};
    std::size_t depthPairMinCount{100};
    double depthMedianAbsMaxM{0.10};
    double depthP95AbsMaxM{0.30};
    double depthValidMinRatio{0.40};
    bool requireVisualUpdates{true};
};

/// 输入/真值话题隔离契约。truthTopics 只允许评价侧读取；playbackInputTopics 是回放白名单。
struct IsolationConfig {
    std::vector<std::string> truthTopics;
    std::vector<std::string> playbackInputTopics;
};

struct SensorRigConfig {
    int schemaVersion{1};
    SensorRig rig;
    MotionContract motion;
    SensorGates gates;
    IsolationConfig isolation;
};

/// 加载并校验 gazebo_sensor_rig.yaml；拒绝未知/重复键、非有限值与自相矛盾配置。
[[nodiscard]] SensorRigConfig loadSensorRigConfig(const std::filesystem::path& path);

/// 校验单个 rig 的数值/速率/基线/外参。失败抛 std::invalid_argument。
void validateSensorRig(const SensorRig& rig);

/// 旧光学系->FLU 旋转：[[0,0,1],[-1,0,0],[0,-1,0]]。
[[nodiscard]] Matrix3 defaultCameraToImuRotation();

/// CameraInfo K（行优先 3x3）与 P（行优先 3x4）；右目 P[0,3] = -fx * baseline。
[[nodiscard]] std::array<double, 9> cameraInfoK(const CameraIntrinsics& camera);
[[nodiscard]] std::array<double, 12> cameraInfoP(const CameraIntrinsics& camera, double baselineM, bool isRight);

/// 左目相机光学系内一点的双目像素投影；用于校验正视差与基线方向。
struct StereoProjection {
    double leftU{0.0};
    double rightU{0.0};
    double disparityPx{0.0};
};
[[nodiscard]] StereoProjection projectStereoPixel(const CameraIntrinsics& camera, double baselineM,
                                                  const Vec3& pointLeftOpticalM);

/// 旧 gazebo_fixture.motion：前 start_s 与 stop_s 之后为零，中间线性 ramp 后正弦；
/// 输出 [vx,vy,vz,wx,wy,wz]（世界系线速度 / 机体系角速度）。时间非有限抛 invalid_argument。
[[nodiscard]] std::array<double, 6> rigMotionVelocity(double timeS, const MotionProfile& profile,
                                                      const MotionContract& contract);

/// 按名称查找运动档；不存在抛 std::invalid_argument。
[[nodiscard]] const MotionProfile& findMotionProfile(const MotionContract& contract, std::string_view name);

/// 合成场景（旧 gazebo_fixture.py 生成的 range_3m/range_5m 房间）。
struct NamedBox {
    std::string name;
    Vec3 centerWorldM{Vec3::Zero()};
    Vec3 sizeM{Vec3::Ones()};
};

struct SyntheticScene {
    std::string name;
    /// 旧 world SDF 中 front_wall 模型 pose 的 x（中心平面，不是近表面）；matrix 用 3.2/5.0 识别场景。
    double frontWallPoseXM{0.0};
    std::array<double, 6> rigPoseWorldXyzRpy{};
    std::vector<NamedBox> boxes;

    [[nodiscard]] const NamedBox* findBox(std::string_view boxName) const;
};

struct ForestProfile {
    std::string name;
    int forestObsNum{0};
    int forestCircleNum{0};
    double forestXSize{0.0};
    double forestCenterX{0.0};
};

struct SceneCatalog {
    int schemaVersion{1};
    std::vector<SyntheticScene> scenes;
    std::vector<ForestProfile> forestProfiles;
};

/// 加载 gazebo_scenes.yaml；要求 floor/front_wall 存在、front_wall 中心 x 与声明一致、盒体有限且尺寸>0。
[[nodiscard]] SceneCatalog loadSceneCatalog(const std::filesystem::path& path);

/// RMUC2027 场地元数据（旧 config/arena/rmuc2027.yaml）。大体积网格资产不随仓库复制。
struct ArenaConfig {
    int schemaVersion{1};
    std::string status;
    bool executionEnabled{false};
    std::filesystem::path worldFile;
    std::string worldName;
    std::string worldFrame;
    std::string units;
    std::string modelUri;
    std::filesystem::path assetSource;
    Vec3 boundsMinM{Vec3::Zero()};
    Vec3 boundsMaxM{Vec3::Zero()};
    std::int64_t visualTriangles{0};
    std::int64_t collisionTriangles{0};
    std::int64_t modelFiles{0};
};

/// 加载并校验 gazebo_arena.yaml；要求 planning_only、execution_enabled=false、world 与 model URI 匹配。
[[nodiscard]] ArenaConfig loadArenaConfig(const std::filesystem::path& path);

struct ArenaFault {
    std::string type;
    std::string trigger;
};

struct ArenaScenario {
    std::string id;
    std::string kind;
    std::string stage;
    std::string objective;
    std::array<double, 4> referenceHoldPoseArenaXyzYaw{};
    std::vector<Vec3> candidateGoalsArenaXyzM;
    std::vector<Vec3> goalOffsetsStartFluM;
    bool executionEnabled{false};
    std::string result;
    std::string expectedDirectSegment;
    std::string referenceBypassEvidence;
    std::string baseCase;
    std::optional<ArenaFault> fault;
};

struct ArenaScenarioCatalog {
    int schemaVersion{1};
    std::string status;
    bool executionEnabled{false};
    std::string mapConfig;
    std::string goalBindingFormula;
    std::vector<std::string> executionPrerequisites;
    std::vector<ArenaScenario> cases;
};

/// 加载 gazebo_arena_scenarios.yaml：校验唯一 id、候选目标与 READY 参考系绑定的离线一致性。
[[nodiscard]] ArenaScenarioCatalog loadArenaScenarios(const std::filesystem::path& path);

/// READY 参考位姿绑定的目标：p_goal = p_ready + Rz(yaw) * offset_start_flu。
/// 仅用于离线场景选择/校验；不得用仿真真值生成正常运行控制目标。
[[nodiscard]] std::vector<Vec3> bindLocalGoals(const Vec3& positionArenaM, double yawRad,
                                               const std::vector<Vec3>& offsetsStartFluM);

/// Gazebo 机体资产目录（旧 airframes JSON + gazebo_airframe.py 的环境变量/默认路径语义）。
struct AirframeSpec {
    std::string id;
    std::string modelName;
    std::string assetsEnv;
    std::string assetsDefault;
    double massKg{0.0};
    std::optional<double> thrustN;
    std::optional<double> torqueRatio;
    std::optional<double> sihClearanceM;
    std::string sourceConfig;
};

struct AirframeCatalog {
    int schemaVersion{1};
    std::vector<AirframeSpec> airframes;
};

[[nodiscard]] AirframeCatalog loadAirframeCatalog(const std::filesystem::path& path);

}  // namespace boomBirds::gazebo
