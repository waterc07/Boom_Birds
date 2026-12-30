#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "common/types/Geometry.hpp"

namespace boomBirds::sitl {

/// 旧 boom_birds_sim/sitl_hold_relay 的可移植纯逻辑：
/// SIH/SITL 启动时在起点悬停，等待 EGO 轨迹首点进入接管距离后放行；
/// 接管后锁定放行（不重放历史轨迹），本类不发布 ROS 消息、不持有发送权。
struct SitlHoldRelayConfig {
    double holdLockMinAltitudeAglM{1.3};  ///< 旧 RuntimeConfig.hold_lock_min_altitude_agl_m
    double handoffMaxDistanceM{0.5};      ///< 旧 handoff_max_distance_m
    double poseTimeoutS{0.2};             ///< 旧 pose_timeout_s；最新位姿超时则拒绝悬停/接管
};

enum class HoldRelayAction : std::uint8_t {
    Suppress = 0,        ///< 不发布任何命令
    PublishHold = 1,     ///< 发布锁存悬停点
    Forward = 2,         ///< 放行 EGO 轨迹命令
    RejectHandoff = 3,   ///< 拒绝跳入已走过的 EGO 轨迹（保持悬停）
};

[[nodiscard]] const char* toString(HoldRelayAction action);

struct HoldRelayDecision {
    HoldRelayAction action{HoldRelayAction::Suppress};
    std::string reason;  ///< 稳定原因码，便于日志/证据
    Vec3 position{Vec3::Zero()};  ///< PublishHold 时为悬停点；Forward 时为 EGO 目标
};

/// 旧 handoffAllowed：命令点与当前位置 3D 距离 <= 门限才允许接管；非有限/门限<=0 一律拒绝。
[[nodiscard]] bool sitlHandoffAllowed(const Vec3& commandRosM, const Vec3& positionRosM,
                                      double maxDistanceM);

class SitlHoldRelay {
public:
    explicit SitlHoldRelay(SitlHoldRelayConfig config = {});

    /// 观测最新机体位置（ROS 局部系，m，相对起飞点地面 z-up）。非有限/时间回退样本忽略。
    /// 首次满足 z >= holdLockMinAltitudeAglM 时锁存悬停点；之后不再改悬停点。
    void observePose(const Vec3& positionRosM, double nowS);

    /// 处理一条 EGO 目标：未锁定悬停时抑制；未 READY 时抑制（已在转发则按旧语义透传）；
    /// 首次 READY 目标必须位于当前位置接管距离内且位姿新鲜，否则 RejectHandoff 并保持悬停。
    [[nodiscard]] HoldRelayDecision onEgoTarget(bool trajectoryReady, const Vec3& targetRosM,
                                                 double nowS);

    /// 生成当前应发布的悬停点。位姿超时（> poseTimeoutS）或已接管后不发布。
    [[nodiscard]] HoldRelayDecision holdSetpoint(double nowS) const;

    void reset();

    [[nodiscard]] bool holdLocked() const { return hold_.has_value(); }
    [[nodiscard]] bool forwarding() const { return forwarding_; }
    [[nodiscard]] bool poseFresh(double nowS) const;
    [[nodiscard]] std::optional<Vec3> holdPosition() const { return hold_; }
    [[nodiscard]] const SitlHoldRelayConfig& config() const { return config_; }

private:
    SitlHoldRelayConfig config_;
    std::optional<Vec3> hold_;
    std::optional<Vec3> latestPose_;
    std::optional<double> latestPoseTimeS_;
    bool forwarding_{false};
};

}  // namespace boomBirds::sitl
