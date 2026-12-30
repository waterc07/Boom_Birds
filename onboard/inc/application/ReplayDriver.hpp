#pragma once

#include "application/CommandLine.hpp"

namespace boomBirds::app {

/// replay 模式驱动：按录制事件的 availableTime 回放输入，仅使用 RecordingCommandSink + dry_run。
/// 不构造任何 MAVROS/真实输出对象，不 import 真实输出路径。
/// 退出码：0=完整回放完成（session COMPLETE 且 mission completed 且无 fault）；
///         3=PARTIAL（事件耗尽或 --max-events 截断，未达 COMPLETE；summary 明确标注）；
///         1=runtime fault（在仍有余量事件时闭锁）或输出写入失败；2=CLI/配置/回放文件错误。
int runReplay(const CommonOptions& options);

}  // namespace boomBirds::app
