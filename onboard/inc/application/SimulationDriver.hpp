#pragma once

#include "application/CommandLine.hpp"

namespace boomBirds::app {

/// simulation 模式驱动：确定性业务时钟 + 仿真世界/机体/传感器 + FlightRuntime（manual 模式）。
/// 每周期顺序：plant.stepTo(t) -> 采样（遥测/导航每控制周期；TMF 按 32x32@15Hz / 16x16@30Hz
/// 标称频率在控制网格上累加采样并记录实际采样时刻）-> pending 按 availableTime 稳定排序 ->
/// 交付 availableTime<=t 的事件并录制 -> runtime.poll() -> evaluator.record(truth, ref)。
/// 终止：sessionTerminal 且 mission 终态，或到达 duration_s（--duration-s 覆盖）。
/// 退出码：0 仅当 session==COMPLETE、mission==Completed、evaluator.landedAfterFlight &&
///         disarmedAtEnd && collisionSamples==0；1 其他运行/判据/写入失败；2 CLI/配置/场景错误。
int runSimulation(const CommonOptions& options);

}  // namespace boomBirds::app
