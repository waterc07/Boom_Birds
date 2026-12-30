#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <istream>
#include <stdexcept>
#include <string>
#include <vector>

#include "hal/replay/ReplayFormat.hpp"

namespace boomBirds {

/// 旧回放输入（旧 flight/onboard/rmuc2027_stream.py::replayFrames 的 frames.jsonl）格式或校验错误。
/// message 带 [file=...] [line=N]（逐行错误）与 [field=...]。
class OldReplayConversionError : public std::runtime_error {
public:
    explicit OldReplayConversionError(const std::string& message) : std::runtime_error(message) {}
};

/// 旧格式 → bb.replay.v1 的转换选项。
struct OldReplayConversionOptions {
    /// 输出元数据覆盖；空字符串字段由转换器填入显式默认值（见 defaultLegacyReplayMetadata）。
    /// schema 必须为 bb.replay.v1。
    ReplayMetadata metadata;
    /// 旧行缺省 epoch（兼容旧数据无 epoch 字段）：必须 >= 1。默认 1；epoch > 1 的旧数据可用行内可选
    /// "epoch" 字段或本选项起播。
    std::uint64_t defaultEpoch{1};
};

/// 转换报告（确定性；供 CLI --report 与测试核对；不包含真值内容本身，只列被丢弃字段名与计数）。
struct OldReplayConversionReport {
    std::size_t rows{0};                  ///< 旧输入非空行数
    std::size_t telemetryEvents{0};       ///< 生成的 VehicleTelemetry 事件数（每行一条）
    std::size_t tmfEvents{0};             ///< 生成的 TmfRawFrame 事件数（每行至多一条）
    std::size_t ignoredImageArrays{0};    ///< 旧 images npz 中无法进入 bb.replay.v1 的图像数组（front/tag 等）
    std::size_t unknownFieldValues{0};    ///< 被忽略的未知旧字段出现次数
    std::vector<std::string> unknownFields;  ///< 去重排序后的未知字段名
    std::size_t droppedTruthFieldValues{0};  ///< 被丢弃的真值字段出现次数（真值绝不出现在输出）
    std::vector<std::string> droppedTruthFields;  ///< 去重排序后的真值字段名（如 tx/ty/tz...）
    std::size_t epochTransitions{0};      ///< 输入行 epoch 递增次数
    std::uint64_t firstEpoch{1};
    std::uint64_t lastEpoch{1};
    bool hasTmf{false};
};

struct OldReplayConversionResult {
    ReplayFile file;
    OldReplayConversionReport report;
};

/// 旧回放格式说明（写入 README，亦供 --help 摘要）：
/// - 输入为旧 replayFrames 的 JSONL 测量行（stamp 秒、attitude_wxyz、imu_frd、flow_frd、gyro_frd、dt、
///   quality、distance、armed、offboard、可选 landed/images/front_stamp/tof_stamp）；
/// - 旧行没有导航估计（x/y/z/vx/vy/vz/yaw）或 PX4 速度估计，转换器不伪造：只输出 VehicleTelemetry，
///   以及可选 TmfRawFrame（images npz 的 tof 数组或行内 "tof" 对象）。因此转换结果不含 NavigationState；
/// - 旧行中额外出现的真值字段（tx/ty/tz/tvx/tvy/tvz/tyaw/tpitch/troll/truth 等）被丢弃并在报告中注明；
/// - 行内可选 "tof" 对象扩展（旧 replayFrames 不读取，但镜像旧 TofFrame 字段）：stamp/encoding/values/
///   valid/no_return；用于保存旧 TofFrame 的编码、有效掩码与 noReturn，而 old images npz 只有默认 slant_mm；
/// - 可选行内 "epoch"（>=1）用于保留时钟代际；缺省用 options.defaultEpoch；同一 epoch 内 stamp 必须严格
///   递增且间隔 <= 150 ms（旧 FlightSession.checkStamp），跨 epoch 允许重新计时与重锚。
[[nodiscard]] OldReplayConversionResult convertOldReplayFile(const std::filesystem::path& inputPath,
                                                              const OldReplayConversionOptions& options = {});

/// 从输入流行转换；sourceName 仅用于错误信息，baseDirectory 用于解析 images 相对路径。
[[nodiscard]] OldReplayConversionResult convertOldReplayStream(std::istream& input,
                                                                const std::filesystem::path& sourceName,
                                                                const std::filesystem::path& baseDirectory,
                                                                const OldReplayConversionOptions& options = {});

/// 旧格式固定元数据默认值：空字段填显式默认（不读取墙钟、不伪造 git/build 信息）。
[[nodiscard]] ReplayMetadata defaultLegacyReplayMetadata(const ReplayMetadata& overrides);

}  // namespace boomBirds
