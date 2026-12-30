#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <span>
#include <utility>

#include "common/types/Geometry.hpp"
#include "common/types/Time.hpp"

namespace boomBirds::navigation {

/// 一条带时间戳的机载 IMU 样本；与旧 rmuc2027_shock.py 的 imu 行对应：
/// [stamp, wx, wy, wz (rad/s，机体系), ax, ay, az (m/s²，机体系)]。
struct ImuSample {
    RuntimeTime stamp{};
    Vec3 gyroRadps{Vec3::Zero()};
    Vec3 accelMps2{Vec3::Zero()};
};

enum class ShockEvent : std::uint8_t {
    None = 0,
    Impact = 1,
    Vibration = 2,
};

[[nodiscard]] const char* toString(ShockEvent event);

/// 旧 ShockRecovery.detect 阈值：冲击峰/角速度、组合门、回稳门、测距可用门、振动窗。
struct ShockConfig {
    Duration detectWindow{milliseconds(100)};       ///< 旧 raw 过滤窗 (t-.10, t] 与 window 保留窗。
    Duration vibrationSpanMin{milliseconds(45)};     ///< 振动判定至少覆盖 0.045 s。
    Duration quietHold{milliseconds(250)};           ///< 回稳窗口：连续 quiet 达到该时长才 stabilized。
    Duration turnActiveWindow{milliseconds(180)};    ///< 旧 t - turnAt < .18：近期转向窗口。
    double turnSpinRadps{2.5};                       ///< spin > 2.5 记录转向时刻。
    double quietAccelMps2{15.0};                     ///< quiet: peak < 15。
    double quietSpinRadps{1.2};                      ///< quiet: spin < 1.2。
    double rangeStableQuietAccelMps2{15.0};          ///< 转向搜索时测距可用需 peak < 15。
    double rangeStableSpinRadps{1.8};                ///< 且 spin < 1.8。
    double rangeStableHorizontalSpinRadps{0.35};     ///< 且横滚/俯仰角速度 < 0.35 rad/s。
    double impactAccelMps2{40.0};                    ///< peak >= 40 -> impact。
    double impactSpinRadps{8.0};                     ///< spin >= 8 -> impact。
    double impactComboAccelMps2{20.0};               ///< 组合门：peak >= 20 且 spin >= 3。
    double impactComboSpinRadps{3.0};
    std::size_t vibrationMinSamples{8};
    double vibrationStdThresholdMps2{7.0};           ///< 主轴去均值标准差 > 7 m/s²。
    int vibrationMinSignChanges{5};                  ///< 主轴符号翻转 >= 5 次。
    std::size_t maxRawSamples{200};                  ///< 旧 imu[-200:]。
};

struct ShockObservation {
    ShockEvent event{ShockEvent::None};
    bool quiet{false};
    bool rangeStable{false};
    bool turnDetected{false};   ///< 本次 detect 出现 spin > 2.5。
    bool turnActive{false};     ///< 距最近转向时刻 < 180 ms（旧 flow-stop 证据使用）。
    bool stabilized{false};     ///< quiet 连续保持 >= quietHold（供恢复状态机衔接）。
    double peakAccelMps2{0.0};
    double peakSpinRadps{0.0};
    double quietDurationS{0.0};
    std::optional<RuntimeTime> lastSampleStamp;
    std::optional<RuntimeTime> turnStamp;
};

/// 冲击纯逻辑检测器：检测窗口/阈值/振动窗/回稳窗口移植自 ShockRecovery.detect。
/// 不访问图像、导航/光流融合、任务状态或 mapper；无真实 IMU 时不会伪造事件。
/// 线程约束：非线程安全，仅由控制线程按时间递增调用；重复时间戳样本由窗口过滤语义处理。
class ShockDetector {
public:
    explicit ShockDetector(ShockConfig config = {});

    /// 输入最近 IMU 窗口（可含更早样本，内部取最后 maxRawSamples 条再按 (max(last,now-.10),now] 过滤）。
    /// 窗口为空/全非有限：quiet=false, rangeStable=false, event=None，不推进 lastSampleStamp。
    [[nodiscard]] ShockObservation detect(RuntimeTime now, std::span<const ImuSample> imuWindow);

    /// 清除峰值/窗口/转向/回稳累计；用于新架次或重新开始检测。
    void reset();

    [[nodiscard]] bool quiet() const { return quiet_; }
    [[nodiscard]] bool rangeStable() const { return rangeStable_; }
    [[nodiscard]] const ShockConfig& config() const { return config_; }

private:
    ShockConfig config_;
    std::optional<RuntimeTime> last_;
    std::optional<RuntimeTime> turnAt_;
    std::optional<RuntimeTime> quietSince_;
    std::deque<std::pair<RuntimeTime, Vec3>> vibrationWindow_;
    double peakAccelMps2_{0.0};
    double peakSpinRadps_{0.0};
    bool quiet_{false};
    bool rangeStable_{false};
};

}  // namespace boomBirds::navigation
