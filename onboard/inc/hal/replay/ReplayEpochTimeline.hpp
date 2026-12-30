#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "hal/replay/ReplayFormat.hpp"

namespace boomBirds {

/// 回放事件相对于回放时钟 epoch 的关系。
/// - Stale：事件 epoch 早于当前时钟 epoch（旧代际输入，必须丢弃，不得送入运行时）；
/// - Current：同一代际，按 availableTime 门控后释放；
/// - Future：事件 epoch 晚于当前时钟 epoch（新代际起点，需要重锚时钟）。
enum class ReplayEpochRelation : std::uint8_t {
    Stale = 0,
    Current = 1,
    Future = 2,
};

/// 回放事件的 epoch 时间线（按文件顺序）。mission_command 没有 DataHeader，继承其前一个带 header
/// 事件的 epoch；若文件开头尚无带 header 事件则为 epoch 1。
struct ReplayEpochTimeline {
    std::vector<std::uint64_t> eventEpochs;  ///< 与 ReplayFile::events 一一对应
    std::uint64_t firstEpoch{1};
    std::uint64_t lastEpoch{1};
    std::size_t transitions{0};  ///< 相邻事件 epoch 变化次数（跨 epoch 重锚次数，不含起始 epoch）
};

/// 回放 epoch 校验结果。ok=false 时 eventIndex 指向首个违规事件，key 为字段名（"epoch" 或
/// "availableTimeNs"），message 可直接写入 ReplayFormatError（加载器会附上行号）。
struct ReplayEpochAnalysis {
    bool ok{true};
    std::size_t eventIndex{0};
    std::string key;
    std::string message;
    ReplayEpochTimeline timeline;
};

/// 分析并校验回放时间线。规则（与旧回放 checkStamp 的“同代际单调、旧代际不接受”一致）：
/// - 带 header 的事件 epoch 必须 >= 1；epoch 必须随文件顺序非递减（新代际可以大于旧代际，
///   允许跨过中间 epoch；出现早于当前 epoch 的旧代际事件即拒绝）；
/// - 同一 epoch 内 availableTime 非递减（相等允许）；epoch 递增时允许 availableTime 回退
///   （新代际时钟重新起算/重锚）；
/// - mission_command 继承当前 epoch，其 availableTime 按当前 epoch 的单调性校验。
/// 空文件返回 ok=true、firstEpoch=lastEpoch=1、transitions=0。
[[nodiscard]] ReplayEpochAnalysis analyzeReplayEpochs(const ReplayFile& file);

/// 事件 epoch 相对时钟 epoch 的分类；纯函数，供 ReplayDriver 与测试使用。
[[nodiscard]] ReplayEpochRelation replayEpochRelation(std::uint64_t eventEpoch, std::uint64_t clockEpoch);

}  // namespace boomBirds
