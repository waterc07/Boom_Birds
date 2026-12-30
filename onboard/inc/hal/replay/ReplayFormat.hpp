#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "common/types/Time.hpp"
#include "common/types/TmfTypes.hpp"
#include "mission/MissionTypes.hpp"

namespace boomBirds {

class ReplayFormatError : public std::runtime_error {
public:
    explicit ReplayFormatError(const std::string& message) : std::runtime_error(message) {}
};

/// 回放文件头的可追溯元数据。字段缺失写 null/unknown，不伪造；供定位源码/配置/场景。
struct ReplayMetadata {
    std::string schema{"bb.replay.v1"};
    std::string recordedAtWall;
    std::uint32_t vehicleId{0};
    std::string platform;
    std::string applicationMode;
    std::string gitBaseline;
    std::string gitDirty;
    std::string submoduleStatus;
    std::string buildType;
    std::string calibrationVersion;
    std::string missionName;
    std::string scenario;
    std::string timeSource;
    std::string inputSource;
};

using ReplayPayload = std::variant<VehicleTelemetry, NavigationState, TmfRawFrame, MissionCommand>;

/// 回放事件同时保留原始采样时间与数据实际可用时间；驱动器只能在 availableTime 到达后释放。
struct ReplayEvent {
    RuntimeTime availableTime{};
    ReplayPayload payload;
};

struct ReplayFile {
    ReplayMetadata metadata;
    std::vector<ReplayEvent> events;
};

/// 读取 bb.replay.v1 JSONL。要校验：schema、字段类型、时间戳有限（整数）、TMF 数组尺寸/编码、
/// TMF 原始数据完整、epoch 时间线（header.epoch 非递减且 >= 1；同一 epoch 内 availableTime 非递减；
/// 跨 epoch 允许新代际重新计时；旧 epoch 事件出现在新代际之后即拒绝；mission_command 继承当前 epoch）。
/// 拒绝未来数据不在此处拼接，由驱动器按 availableTime/epoch 门控释放。
ReplayFile loadReplayFile(const std::filesystem::path& path);

/// 写入 JSONL；元数据行 + 事件行。写入失败抛 ReplayFormatError。
void writeReplayFile(const std::filesystem::path& path, const ReplayFile& file);

/// 仿真/测试录制器：收集输入事件与元数据，按 epoch 时间线校验（同 epoch 内 availableTime 非递减，
/// 允许同时间稳定追加；epoch 递增时允许新代际重新计时；旧 epoch 回归拒绝）。
class ReplayRecorder {
public:
    explicit ReplayRecorder(ReplayMetadata metadata);

    void record(const ReplayEvent& event);
    void recordTelemetry(RuntimeTime availableTime, const VehicleTelemetry& telemetry);
    void recordNavigation(RuntimeTime availableTime, const NavigationState& navigation);
    void recordTmf(RuntimeTime availableTime, const TmfRawFrame& frame);
    void recordMission(RuntimeTime availableTime, const MissionCommand& command);

    [[nodiscard]] const ReplayFile& file() const { return file_; }
    void write(const std::filesystem::path& path) const;

private:
    ReplayFile file_;
};

}  // namespace boomBirds
