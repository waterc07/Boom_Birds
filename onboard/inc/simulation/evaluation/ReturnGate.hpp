#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

namespace boomBirds::evaluation {

/// 场地 HOME 参考（ENU m / yaw 度）；旧 ReturnGate/return 模块使用全局 HOME，这里改为显式输入。
struct HomePose {
    double xM{0.0};
    double yM{0.0};
    double zM{0.0};
    double yawDeg{0.0};
};

/// 旧 rmuc2027_return.Fix：时间 s、位置 ENU m、yaw 度、epoch 字符串、有效性与地图锚点。
struct ReturnFix {
    double timeS{0.0};
    double xM{0.0};
    double yM{0.0};
    double zM{0.0};
    double yawDeg{0.0};
    std::string epoch;
    bool valid{true};
    bool anchor{false};
};

/// 旧 rmuc2027_return.wrap：角度归一到 [-180, 180) 度。
[[nodiscard]] double wrapHeadingDeg(double degreesValue);

/// 旧 homeScore：场地系终点误差（xy m、z m、yaw deg）与入窗判定（xy<=0.10、z<=0.08、yaw<=8）。
struct HomeScoreResult {
    double xyM{0.0};
    double zM{0.0};
    double yawDeg{0.0};
    bool inWindow{false};
};
[[nodiscard]] HomeScoreResult homeScore(const std::array<double, 4>& poseXyzYaw, const HomePose& home);

/// 旧 ReturnGate：换代/断流后废止旧授权，仅原地等待重定位；不推演失效期间位姿。
/// 状态字符串与旧实现逐字一致：clock/stale/invalid/old_epoch/discontinuity/jump/hold_expired/
/// no_origin/no_anchor/outside_hold/confirming/ready。超时 MAX_AGE=0.20 s；首次确认 3 帧且间隔>=0.12 s；
/// 换代后必须 anchor 且距 lastGood<=1 m/25 deg；跳变门限 0.20+3.5*dt m、10+150*dt deg；停顿 8 s 过期。
class ReturnGate {
public:
    explicit ReturnGate(const HomePose& home);

    [[nodiscard]] std::string update(const ReturnFix& fix, double nowS);
    [[nodiscard]] std::optional<std::vector<std::array<double, 3>>> route(double nowS) const;
    [[nodiscard]] bool ready() const { return ready_; }

private:
    [[nodiscard]] std::string hold(const char* reason);

    HomePose home_;
    std::optional<double> lastTimeS_;
    unsigned long long latestEpoch_{0};
    std::optional<ReturnFix> lastGood_;
    bool ready_{false};
    std::vector<ReturnFix> pending_;
    std::vector<std::array<double, 3>> trail_;
};

/// 旧 follow：估计系下 20 Hz 速度反馈、理想速度响应（速度限幅 3 m/s、竖直 ±0.35 m/s、航向 60 deg/s），
/// 末点只尝试交接到下视；到达 HOME 0.025 m/2 deg 内或 1200 步（60 s）超时返回 nullopt。
/// 输入 route 至少 2 个 ENU 点（m）；起点 yaw 度；只用于离线回库评价，不生成飞控指令。
[[nodiscard]] std::optional<std::vector<std::array<double, 4>>> followReturnRoute(
    const std::vector<std::array<double, 3>>& route, double startYawDeg, const HomePose& home);

/// 旧 frozenFrame：锁定启动时场地系平移与航向残差，保留其对后续位移的影响。
/// 输入估计轨迹每行 [x,y,z,yaw]（m/度）、startTruth [x,y,z,yaw]；输出同形实际轨迹。
[[nodiscard]] std::vector<std::array<double, 4>> frozenFrame(
    const std::vector<std::array<double, 4>>& estimate, const std::array<double, 4>& startTruth);

}  // namespace boomBirds::evaluation
