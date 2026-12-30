#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "common/types/DomainTypes.hpp"
#include "common/types/Status.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "config/SensorConfig.hpp"
#include "hal/common/mavros/Ros2MavrosWire.hpp"
#include "hal/interface/ICommandSink.hpp"
#include "runtime/clock/IClock.hpp"

namespace boomBirds {

struct Ros2MavrosOptions {
    std::string nodeName{"bb_core"};
    std::string mavrosNamespace{"/mavros"};
    config::OdometryConfig odometry;
    bool gazeboClock{false};
    std::string tmfTopic{"/boom_birds/tmf_slant_mm"};
    /// 增强 TMF 真实契约话题（sensor_msgs/Image，encoding="tmf8829_v1" 原子包）。
    /// 空串表示不订阅；默认 /boom_birds/tmf_raw。两个 TMF 话题按 Image.encoding 分派，
    /// 16UC1 走旧路径、tmf8829_v1 走增强契约；与 tmfTopic 相同会让 start() 返回
    /// ros2_bridge_tmf_topics_conflict（避免同一消息被两个订阅重复处理）。
    std::string tmfRawTopic{"/boom_birds/tmf_raw"};
    /// TMF 校验配置：增强包声明的最大斜距(mm)不得超过对应模式 config 量程
    /// （16x16 用 maxSlantRange16M，32x32 用 maxSlantRangeM）；默认与 onboard.yaml 一致。
    config::TmfConfig tmfConfig{};
    /// MAVROS 速度话题（相对 mavrosNamespace 的 leaf，默认 local_position/velocity_local）。
    /// MAVROS 2.15.1 的 local_position 插件把 PX4 LOCAL_POSITION_NED 线速度转换为 local ENU 后发布
    /// （TwistStamped；header.frame_id 可能标为 base_link，但数值是 ENU，不能按 frame_id 旋转）；
    /// bridge 转回 NED 写入 VehicleTelemetry.px4VelocityNedMps，并按 mavrosVelocityTimeout 判时效。
    /// 必须为非空、相对 mavrosNamespace 的 leaf（不得以 / 开头）；否则 start() 报
    /// ros2_bridge_velocity_topic_empty / ros2_bridge_velocity_topic_must_be_relative。
    /// 订阅不到/数据过期时 estimateValid=false（不伪造速度）。
    std::string mavrosVelocityLocalTopic{"local_position/velocity_local"};
    /// PX4 速度估计时效；超过该时间未收到新速度样本则 px4VelocityEstimateValid=false。
    /// 必须 > 0（0 报 ros2_bridge_velocity_timeout_zero，负值报 ..._negative）；默认 150 ms
    /// 与本批默认配置的 telemetry_timeout_ms 对齐（该选项目前为代码选项，不通过 YAML 配置）。
    Duration mavrosVelocityTimeout{milliseconds(150)};
    Duration mavrosStateTimeout{seconds(2.0)};
    Duration extendedStateTimeout{seconds(1.5)};
    std::shared_ptr<IClock> clock;  ///< 必填：把 ROS 消息时间映射到业务时域并生成 receiveTime。
};

/// ROS 2 / MAVROS 适配层。只负责消息与内部类型互转，不包含任务/会话/速度控制逻辑。
/// 输入回调可能在 ROS executor 线程调用；调用方必须把数据投递到 FlightRuntime 的线程安全入口。
/// 输出 sink 只能由 OutputGate 调用；本类不提供 arm/模式切换/参数写接口。
class Ros2MavrosBridge {
public:
    using TelemetryHandler = std::function<void(const VehicleTelemetry&)>;
    using NavigationHandler = std::function<void(const NavigationState&)>;
    using TmfHandler = std::function<void(const TmfRawFrame&)>;

    Ros2MavrosBridge(Ros2MavrosOptions options, TelemetryHandler telemetryHandler,
                     NavigationHandler navigationHandler, TmfHandler tmfHandler);
    ~Ros2MavrosBridge();

    Ros2MavrosBridge(const Ros2MavrosBridge&) = delete;
    Ros2MavrosBridge& operator=(const Ros2MavrosBridge&) = delete;

    /// 创建 ROS 2 节点、订阅并启动 executor 线程。重复调用幂等；本类拥有进程级 rclcpp init/shutdown。
    Status start();
    void stop();
    [[nodiscard]] bool isRunning() const;

    /// 启动仿真时等待 DDS 匹配，不发送探测指令。运行期间的检查仍由 sink 执行。
    [[nodiscard]] Status waitForSetpointSubscriber(Duration timeout) const;

    /// 唯一真实输出 sink。创建后由 OutputGate 持有；若未启动返回 nullptr。
    [[nodiscard]] std::unique_ptr<ICommandSink> createCommandSink();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace boomBirds
