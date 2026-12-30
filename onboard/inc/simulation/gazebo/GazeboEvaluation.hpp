#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/Geometry.hpp"
#include "simulation/gazebo/GazeboConfig.hpp"

namespace boomBirds::gazebo {

/// 位姿样本：时间秒、世界 ENU 位置米、机体 FLU->世界 ENU 姿态（w,x,y,z）。
/// 仅用于仿真/离线真值与估计评价；不得进入正式业务输入。
struct PoseSample {
    double timeS{0.0};
    Vec3 positionEnuM{Vec3::Zero()};
    Quaternion orientationWxyz{Quaternion::Identity()};
};

struct PoseErrorSample {
    double timeS{0.0};
    Vec3 truthPositionEnuM{Vec3::Zero()};
    Vec3 alignedEstimatePositionEnuM{Vec3::Zero()};
    double positionErrorM{0.0};
    double orientationErrorDeg{0.0};
};

struct TimeWindowError {
    double startS{0.0};
    double endS{0.0};
    std::size_t samples{0};
    double rmseM{0.0};
    double maxErrorM{0.0};
};

/// 旧 gazebo_evaluate.poseErrors 的完整结果；只对齐初始平移与偏航，不拟合尺度。
struct PoseErrors {
    std::size_t samples{0};
    double firstOutputSimS{0.0};
    double positionRmseM{0.0};
    double positionP95M{0.0};
    double endpointErrorM{0.0};
    double orientationP95Deg{0.0};
    bool scaleFitted{false};
    double yawAlignmentRad{0.0};
    double referenceTravelM{0.0};
    double maxPoseGapSimS{0.0};
    std::vector<PoseErrorSample> trajectory;
    std::vector<TimeWindowError> errorByTimeWindow;
};

/// 旧 evaluate() 中 VIO 门限所需上下文：采集首帧仿真时间与原始图像时间戳（秒）。
struct PoseGateContext {
    double initialSimS{0.0};
    std::vector<double> imageStampsS;
};

struct PoseGateResult {
    bool pass{false};
    double firstPoseElapsedSimS{0.0};
    double poseCoverage{0.0};
    bool visualUpdatesObserved{false};
    std::vector<std::string> failures;
};

/// 计算真值与估计的轨迹误差：估计先裁剪到真值时间范围，真值位置线性插值、姿态 SLERP；
/// 用第一条重叠姿态的航向差与首位置平移对齐，不拟合尺度。要求真值时间严格递增、姿态单位范数。
/// 结果含 RMSE、P95（线性插值分位）、终点误差、姿态 P95、参考轨迹行程、最大姿态间隔与 0..45 s 时间窗。
[[nodiscard]] PoseErrors evaluatePoseErrors(const std::vector<PoseSample>& truth,
                                           const std::vector<PoseSample>& estimate);

/// 按旧 evaluate 的 VIO 门限判定（数量/初始化耗时/覆盖率/位置 RMSE/终点/姿态 P95/视觉更新）。
[[nodiscard]] PoseGateResult evaluatePoseGates(const PoseErrors& errors, const SensorGates& gates,
                                                const PoseGateContext& context, bool visualUpdatesObserved);

struct ImuSample {
    double timeS{0.0};
    Vec3 linearAccelerationMps2{Vec3::Zero()};
    Vec3 angularVelocityRadps{Vec3::Zero()};
};

/// 旧 gazebo_fixture.checkImuTruth 的结果；仅数据评估，不作为飞控输入。
struct ImuTruthCheck {
    bool passCheck{false};
    std::string reason;
    double accelErrorP95Mps2{0.0};
    double gyroErrorP95Radps{0.0};
    Vec3 measuredWorldAccelRangeMps2{Vec3::Zero()};
    Vec3 truthPositionRangeM{Vec3::Zero()};
};

/// 用真值位姿差分核验 IMU 比力/角速度；仅保留时间严格位于真值内窗的 IMU 样本。
/// 门限沿用旧实现：加速度 P95<=0.05 m/s²、角速度 P95<=0.02 rad/s、世界加速度行程>0.05、
/// 真值高度行程>0.01 m，避免“只改速度、无物理加速度”的伪造 IMU 通过。
[[nodiscard]] ImuTruthCheck checkImuTruth(const std::vector<PoseSample>& truth,
                                          const std::vector<ImuSample>& imu);

/// 旧 gazebo_evaluate.estimatorDiagnostics 的诊断字段（OpenVINS 日志文本解析，无 ROS 依赖）。
struct EstimatorDiagnostics {
    bool available{false};
    bool initializationSuccess{false};
    std::size_t zuptAccepted{0};
    std::size_t zuptRejected{0};
    std::size_t msckfUpdateFrames{0};
    std::size_t msckfNonzeroUpdateFrames{0};
    std::size_t msckfUpdatedFeaturesTotal{0};
    std::size_t msckfLast100NonzeroFrames{0};
    std::optional<Vec3> finalGyroBiasRadS;
    std::optional<Vec3> finalAccelBiasMps2;
    bool stateFileExists{false};
};

/// 纯文本解析（用于离线测试）；available 置 true。忽略 ANSI 颜色；非零 MSCKF 更新帧才计有效视觉更新。
[[nodiscard]] EstimatorDiagnostics parseEstimatorDiagnostics(std::string_view logText, bool stateFileExists);

/// 读取日志文件并解析；日志不存在时 available=false（与旧实现一致）。
[[nodiscard]] EstimatorDiagnostics loadEstimatorDiagnostics(const std::filesystem::path& logPath,
                                                            bool stateFileExists);

/// 深度评价固定 ROI 与像素合约（旧 evaluate：320x240、32FC1、中心 [40,200)x[60,280)）。
inline constexpr int kDepthWidth = 320;
inline constexpr int kDepthHeight = 240;
inline constexpr int kDepthRoiTop = 40;
inline constexpr int kDepthRoiBottom = 200;
inline constexpr int kDepthRoiLeft = 60;
inline constexpr int kDepthRoiRight = 280;
inline constexpr int kDepthRoiWidth = kDepthRoiRight - kDepthRoiLeft;
inline constexpr int kDepthRoiHeight = kDepthRoiBottom - kDepthRoiTop;
inline constexpr std::size_t kDepthRoiPixels =
    static_cast<std::size_t>(kDepthRoiWidth) * static_cast<std::size_t>(kDepthRoiHeight);
inline constexpr double kDepthMinReferenceM = 0.2;
inline constexpr double kDepthMaxReferenceM = 15.0;

struct DepthContract {
    std::string encoding{"32FC1"};
    int width{kDepthWidth};
    int height{kDepthHeight};
    bool containsInf{false};
    bool containsZero{false};

    [[nodiscard]] bool valid() const {
        return encoding == "32FC1" && width == kDepthWidth && height == kDepthHeight && !containsInf && !containsZero;
    }
};

/// 已按旧 ROI [40,200)x[60,280) 裁剪的观测/真值深度（米）；仅评价侧持有，不进入业务输入。
struct DepthFrame {
    DepthContract contract;
    std::vector<float> observedRoiM;
    std::vector<float> expectedRoiM;
};

struct DepthEvidence {
    std::size_t outputFrames{0};
    std::size_t unmatchedOutputStamps{0};
    std::vector<DepthFrame> matchedFrames;
};

struct DepthRangeBin {
    double minM{0.0};
    double maxM{0.0};
    std::size_t pixels{0};
    double medianAbsoluteErrorM{0.0};
    double p95AbsoluteErrorM{0.0};
};

/// 旧 gazebo_evaluate 深度指标（距离误差）：绝对值中位数/P95、按真值距离分桶误差、有效像素比与合约。
struct DepthEvaluation {
    std::size_t matchedFrames{0};
    std::size_t outputFrames{0};
    std::size_t unmatchedOutputStamps{0};
    bool contractsPass{true};
    std::vector<int> roi;
    std::vector<DepthRangeBin> errorByReferenceRange;
    std::optional<double> medianAbsoluteErrorM;
    std::optional<double> p95AbsoluteErrorM;
    std::optional<double> meanValidRatio;
    std::optional<double> medianSignedErrorM;
    bool pass{false};
};

/// 评价深度残差；ROI 向量长度必须为 160*220=35200。仅有限观测且真值在 [0.2,15] m 的像素参与误差。
[[nodiscard]] DepthEvaluation evaluateDepth(const DepthEvidence& evidence, const SensorGates& gates);

/// 任务级真值评价（新组合，非旧 flight/evaluation 任务评分器）：到达、碰撞、轨迹与门通过比例。
struct MissionEvaluationSpec {
    double arrivalRadiusM{0.30};
    double bodyRadiusM{0.08};
    double groundHeightM{0.0};
    std::vector<NamedBox> obstacles;
};

struct MissionEvaluation {
    std::size_t samples{0};
    double finalGoalDistanceM{0.0};
    double minGoalDistanceM{0.0};
    bool arrivalAchieved{false};
    std::optional<double> arrivalTimeS;
    std::size_t collisionSamples{0};
    bool collisionFree{true};
    std::optional<PoseErrors> trajectory;
    bool trajectoryGatePassed{false};
    /// 三个等权门（到达/无碰撞/轨迹门限）通过比例；不是旧比赛/任务评分。
    double gateScore{0.0};
    bool passed{false};
    std::vector<std::string> failedGates;
};

/// 评价真值轨迹相对目标与障碍：到达半径(默认 0.30 m，旧 goal_tolerance_m)、碰撞半径(0.08 m，新自研仿真假设)、
/// 轨迹门限取 SensorGates 的 RMSE/终点/姿态 P95。真值只进评价侧；碰撞/到点判定不参与控制。
[[nodiscard]] MissionEvaluation evaluateMissionTruth(const std::vector<PoseSample>& truth,
                                                     const std::vector<PoseSample>& estimate,
                                                     const Vec3& goalArenaM,
                                                     const MissionEvaluationSpec& spec,
                                                     const SensorGates& gates);

}  // namespace boomBirds::gazebo
