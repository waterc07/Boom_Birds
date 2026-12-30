#pragma once

#include <array>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds::evaluation {

/// 旧 global_eval / active_eval 的六维位姿 [x,y,z,yaw,pitch,roll]（m、rad）与统计。
using Pose6 = std::array<double, 6>;

/// 旧 global.wrap：弧度归一到 [-pi, pi)。
[[nodiscard]] double wrapRadiansPi(double radiansValue);

/// 旧 global.mirror：X/Y 取反、yaw 旋转 pi 后归一；不镜像 z/pitch/roll。
[[nodiscard]] Pose6 mirrorPose(const Pose6& pose);

struct PoseDistanceResult {
    double normM{0.0};
    double yawRad{0.0};
};
[[nodiscard]] PoseDistanceResult poseDistance(const Pose6& lhs, const Pose6& rhs);

struct GlobalPoseClass {
    std::string label{"none"};  // none | correct | mirror | other
    std::optional<double> normM;
    std::optional<double> xyM;
    std::optional<double> yawDeg;
};

/// 旧 global_eval.classify：correct 需位置范数<=0.20 m 且 |yaw|<=5 deg；否则检查关于场地中心的镜像位姿。
/// estimate 缺失 -> none；估计含非有限值 -> 抛 std::invalid_argument（旧 ValueError("invalid output")）。
[[nodiscard]] GlobalPoseClass classifyGlobalPose(const Pose6& target, const std::optional<Pose6>& estimate);

/// 通用统计（mean/median/p95/max）；旧 np.r_[mean, percentile([50,95,100])].round(6)。
struct SummaryStats {
    double mean{0.0};
    double median{0.0};
    double p95{0.0};
    double max{0.0};
};

struct GlobalScoreRow {
    bool ok{false};
    std::string result{"reject"};  // correct | mirror | other | reject
    std::string raw{"other"};
    std::string reason;
    double elapsedMs{0.0};
    std::optional<double> xyzM;
    std::optional<double> xyM;
    std::optional<double> yawDeg;
    bool opposite{false};
    std::string pair;
};

struct GlobalSummary {
    int n{0};
    std::map<std::string, int> raw;
    std::map<std::string, int> result;
    std::map<std::string, int> reasons;
    std::map<int, int> correctPerPair;
    std::optional<SummaryStats> ms;
    std::optional<SummaryStats> xyz;
    std::optional<SummaryStats> xy;
    std::optional<SummaryStats> yawDeg;
    std::optional<SummaryStats> acceptedXyz;
    std::optional<SummaryStats> acceptedYaw;
    int strict10cm{0};
    int wrongSide{0};
};

/// 旧 global_eval.summarize：统计不隐藏错误输出；xyz/xy/yaw 只统计 result==correct，accepted* 统计 ok==true。
[[nodiscard]] GlobalSummary summarizeGlobal(const std::vector<GlobalScoreRow>& rows);

// ===== active_eval / 主动转头回放的纯选择与统计 =====

/// 旧 TURN_KEYS 表：仅上三角 a<b 的实测相对转角（rad）；angleBetween 会按旧递归规则取符号并 wrap。
struct TurnAngleTable {
    std::array<std::array<double, 8>, 8> values{};
};
[[nodiscard]] TurnAngleTable defaultTurnAngleTable(double stepRad = 3.14159265358979323846 / 4.0);
[[nodiscard]] double angleBetween(const TurnAngleTable& turns, int a, int b);

/// 旧 active_eval 帧证据（无 id：编号不进入控制策略）。
struct ViewEvidence {
    bool ok{false};
    std::string reason;
    double elapsedMs{0.0};
    std::optional<Pose6> pose;
};

struct ViewChoice {
    std::optional<std::string> views;
    std::optional<Pose6> pose;
    int last{-1};
    int count{0};
    double turnDeg{0.0};
    std::vector<std::string> reason;
    double elapsedMs{0.0};
};

using ViewAngleFn = std::function<double(int, int)>;
using PairPolicy = std::function<std::optional<std::pair<int, int>>(const std::vector<ViewEvidence>&, const ViewAngleFn&)>;

inline constexpr std::array<int, 3> kBaselineOrder{0, 1, 7};
inline constexpr std::array<int, 3> kTightOrder{0, 1, 7};
inline constexpr std::array<int, 3> kThreeOrder{0, 1, 2};
inline constexpr std::array<int, 8> kActiveOrder{0, 1, 2, 3, 4, 5, 6, 7};

/// 旧 previousPair：固定 0°/+45°/-45° 的 (0,1)→(0,2)→(1,2) 门限（xy<=0.18 m、|z|<=0.18 m、|wrap(dyaw-angle)|<=0.126 rad）。
[[nodiscard]] std::optional<std::pair<int, int>> previousPairPolicy(const std::vector<ViewEvidence>& views,
                                                                    const ViewAngleFn& angle);

/// 旧 active_eval.choose：按给定顺序消费已曝光帧；策略只能看到已消费帧；返回首次配对与累计计时/转角。
/// 顺序含非法索引抛 std::out_of_range（旧 IndexError）；策略返回不合法配对抛 std::invalid_argument。
[[nodiscard]] ViewChoice chooseViews(const std::vector<ViewEvidence>& frames, const TurnAngleTable& turns,
                                     const std::vector<int>& order, const PairPolicy& policy);

struct ActiveTruth {
    std::string id;
    int pair{0};
    int band{0};
    double xM{0.0};
    double yM{0.0};
    double zM{0.0};
    double yawRad{0.0};
    double pitchRad{0.0};
    double rollRad{0.0};
};

struct ActiveEvalRow {
    std::string id;
    int pair{0};
    std::string method;
    int band{0};
    std::string side;       // X+ | X-
    std::string direction;  // in | out
    std::string result;     // correct | mirror | other | reject
    bool opposite{false};
    std::string views;      // 或 "none"
    int count{0};
    double turnDeg{0.0};
    double pureTurnS{0.0};
    double elapsedMs{0.0};
    std::optional<double> xyzM;
    std::optional<double> xyM;
    std::optional<double> yawDeg;
    std::string reasons;
};

/// 旧 active_eval.evaluate：封存选择后再用真值评分；target yaw 按最后观测视角偏置，检查 X 侧镜像与反向。
[[nodiscard]] ActiveEvalRow evaluateActiveView(const ActiveTruth& truth, const ViewChoice& item,
                                               const std::string& method);

struct ActiveSummary {
    int n{0};
    int correct{0};
    int reject{0};
    int wrong{0};
    int mirror{0};
    int opposite{0};
    std::optional<double> wrongPct;
    std::optional<double> wrongPerAcceptedPct;
    std::optional<double> correctPct;
    std::optional<double> rejectPct;
    std::map<int, int> correctPerPair;
    std::optional<SummaryStats> ms;
    std::optional<SummaryStats> acceptedMs;
    std::optional<SummaryStats> xyz;
    std::optional<SummaryStats> xy;
    std::optional<SummaryStats> yaw;
    std::optional<SummaryStats> frames;
    std::optional<SummaryStats> turnDeg;
    std::optional<SummaryStats> pureTurnS;
    std::map<int, int> byFrame;
    std::map<std::string, int> reasons;
};

/// 旧 active_eval.summarize：错误（other/mirror）单列，不能以均值掩盖；accepted 指 result!=reject。
[[nodiscard]] ActiveSummary summarizeActive(const std::vector<ActiveEvalRow>& rows);

}  // namespace boomBirds::evaluation
