#pragma once

#include <memory>
#include <optional>

#include "perception/front/FrontGeometry.hpp"
#include "perception/front/RadarTypes.hpp"
#include "perception/vision/ImageFrame.hpp"

namespace boomBirds::front {

/// 前视单目七点检测（BB-R7-1120-v1）。纯几何/图像算法：不依赖队伍、场地位姿、导航或真值。
/// 输入必须为 640x480 的 8 位图像（Mono8/Rgb8/Bgr8；RGB/BGR 按旧流程转灰度），并显式传入曝光时 pitch/roll。
/// 输出七个圆点像素；不推断板/队伍/机体位姿，也不读取任何测绘或导航状态。
/// 每个实例持有预计算采样网格，非线程安全；每个线程独占一个实例。
class RadarDetector {
public:
    /// camera 必须显式提供前视内参（旧实现使用 FOCAL/CENTER 常量；本模块不提供默认值）。非法相机抛 std::invalid_argument。
    explicit RadarDetector(FrontCameraModel camera);
    ~RadarDetector();

    RadarDetector(const RadarDetector&) = delete;
    RadarDetector& operator=(const RadarDetector&) = delete;

    [[nodiscard]] const FrontCameraModel& camera() const noexcept;
    [[nodiscard]] static constexpr const char* name() noexcept { return "radar_seven_dot"; }

    /// 正例返回七点观测；无效帧、无/缺点、遮挡、矛盾候选、参数越界均返回 nullopt，不抛异常。
    /// pitchRad/rollRad 为曝光时刻的俯仰/横滚，绝对值必须 <= 0.55 rad。
    [[nodiscard]] std::optional<RadarObservation> detect(const ImageFrame& frame, double pitchRad, double rollRad) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace boomBirds::front
