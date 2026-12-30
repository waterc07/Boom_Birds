#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "common/types/Geometry.hpp"
#include "navigation/mapping/MappingTypes.hpp"

namespace boomBirds::navigation {

/// 旧 perception.rmuc2027_tof_input.TofFrame 的三种深度编码。
enum class EchoDepthEncoding : std::uint8_t {
    SlantMillimeters = 0,  ///< 斜距毫米：65535 为无效哨兵，换算轴向深度需乘 axialFactor。
    AxialMillimeters = 1,  ///< 前轴深度毫米。
    AxialMeters = 2,       ///< 前轴深度米。
};

[[nodiscard]] const char* toString(EchoDepthEncoding encoding);

/// 一帧待解码分区深度（row-major，首行在上、首列在左）。values 为原始码值（mm）或米；
/// 非有限、<=0、mm 编码 >=65535、validMask=0 均视为无效分区（+inf），但不能当作空闲：
/// 只有来源明确 noReturnConfirmed=true 时全无效帧才解码为“确认无回波”。
struct EchoDepthFrame {
    double stampSeconds{0.0};
    EchoDepthEncoding encoding{EchoDepthEncoding::SlantMillimeters};
    std::vector<double> values;
    /// 空 = 来源未提供有效性位；非空时必须逐区等长，0 无效、非 0 有效，全 0 视为无有效掩码（旧 mask.any() 检查）。
    std::vector<std::uint8_t> validMask;
    bool noReturnConfirmed{false};
};

/// 解码结果：axialDepthM 为轴向深度（米），无效分区为 +inf（与旧 _depth 的 np.where(..., inf) 一致）。
struct EchoDepthResult {
    MappingStatus status;
    std::vector<double> axialDepthM;
    std::size_t validZoneCount{0};
    double stampSeconds{0.0};
};

/// 投影输入：轴向深度 + 机体 FLU->场地 ENU 旋转 + 航向 + 可选目标/速度走廊。
struct EchoProjectionInput {
    std::vector<double> axialDepthM;
    Vec2 sensorPositionEnuM{Vec2::Zero()};
    Matrix3 bodyFluToWorldEnu{Matrix3::Identity()};
    double yawEnuRad{0.0};
    /// velocity 与 target 必须同时提供或同时省略；半缺省视为非法配置（旧实现会静默退回航向走廊）。
    std::optional<Vec2> velocityEnuMps;
    std::optional<Vec2> targetEnuM;
    bool docking{false};
    bool includeBoundary{false};
};

/// 投影结果：cloudEnuM 为落在高度带 |z| < 0.165 m 内的回波（ENU 米）；laneDistancesM 为进入
/// 航向/目标/速度走廊的纵向（或目标走廊下为水平）距离；boundary 仅在 includeBoundary 时非空，
/// 与 cloud 等长，首列/末列点为 1（clipped）。
struct EchoProjection {
    std::vector<Vec2> cloudEnuM;
    std::vector<double> laneDistancesM;
    std::vector<std::uint8_t> boundary;
};

struct EchoProjectionResult {
    MappingStatus status;
    EchoProjection projection;
};

/// 旧 perception.rmuc2027_tof_input 的深度编码与 project 纯函数迁移（无 ROS/控制器/历史姿态插值）。
/// 每区射线为前轴深度 1 m 时的机体 FLU 方向向量（x=1），offset 为光心偏移；只做数值投影与走廊判定。
/// 线程模型：构造后只读、可并发调用 const 方法；不读取仿真真值或设备。
class EchoProjector {
public:
    /// raysBodyFlu 按 row-major 存 N*N 条射线（N 仅支持 16/32），每条长度须 >= 1-1e-6；
    /// 非法尺寸、非有限值、过短射线或非有限偏移抛 std::invalid_argument。
    EchoProjector(std::vector<Vec3> raysBodyFlu, const Vec3& opticalOffsetBodyFluM);

    [[nodiscard]] std::uint8_t zonesPerSide() const noexcept { return zonesPerSide_; }
    [[nodiscard]] std::size_t zoneCount() const noexcept { return axialFactor_.size(); }
    [[nodiscard]] const Vec3& opticalOffsetBodyFluM() const noexcept { return offset_; }

    /// 解码分区深度。非法值尺寸/未知编码/掩码非法/无有效分区且未确认无回波均显式拒绝。
    [[nodiscard]] EchoDepthResult decodeDepth(const EchoDepthFrame& frame) const;

    /// 投影轴向深度为 ENU 回波、走廊距离与边缘标志。位置/航向/旋转/位移非有限或旋转非正交抛错状态。
    [[nodiscard]] EchoProjectionResult project(const EchoProjectionInput& input) const;

private:
    std::uint8_t zonesPerSide_{0};
    std::vector<Vec3> rays_;
    std::vector<double> axialFactor_;
    Vec3 offset_;
};

}  // namespace boomBirds::navigation
