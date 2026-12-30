#pragma once

#include <array>
#include <vector>

namespace boomBirds::evaluation {

/// 三个移动箱的真实场地 ENU 位置（m）；仅评价侧读取，用于判定首段 P01→W1 同步横穿。
struct MoverTripletSample {
    std::array<std::array<double, 3>, 3> boxesM{};
};

/// 旧 rmuc2027_moving.crossingTimes 的纯几何部分：只认首段飞行期间在 P01 到 W1 线段上真实发生的穿越。
/// 单位：时间 s、坐标 m、unit 为无量纲单位方向、length/start/end m/s；home 为 HOME 的 (x,y) m。
/// 三箱相邻真值线性插值得到过线时刻，再取各自最近时刻三元组；三者极差 <=0.050001 s 才算同步穿越。
/// 返回每个同步穿越三元组（按第一箱过线时间升序）；任一箱无过线返回空，不做最近时间硬配。
[[nodiscard]] std::vector<std::array<double, 3>> crossingTimes(
    const std::vector<double>& timesS, const std::vector<MoverTripletSample>& boxesM,
    const std::array<double, 2>& unit, double lengthM, double startS, double endS, double homeX, double homeY);

}  // namespace boomBirds::evaluation
