#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace boomBirds::evaluation {

/// 实时单目观测记录中的单个检测框（像素，x/y 左上角，w/h 宽高，score 0..1）。坐标均为旧 640x480 画面。
struct ScreenDetection {
    std::string kind;
    std::optional<std::string> side;
    double x{0.0};
    double y{0.0};
    double width{0.0};
    double height{0.0};
    double score{0.0};
};

/// plates.jsonl 一行的只读投影；stamp 为曝光时间 s，submit/ready 为单调时钟 ns，哈希为 SHA-256 十六进制。
struct ScreenRecord {
    int frame{0};
    double stampS{0.0};
    std::int64_t submitNs{0};
    std::int64_t readyNs{0};
    std::vector<ScreenDetection> detections;
    std::string photoSha256;
    std::string overlaySha256;
};

/// 旧 recorded_screens 的数据视图：records 按帧索引；loop.csv 的 (t,start_ns) 原值经 round(t,6) 建表；
/// cutoff 为 returned 对应控制周期 start_ns。文件读取/JSON 解析由适配器完成，本模块只做纯校验。
struct ScreenEvidence {
    std::map<int, ScreenRecord> records;
    std::map<std::int64_t, std::int64_t> cycleStartNsByMicros;
    std::int64_t cutoffNs{0};
};

struct ScreenSample {
    int frame{0};
    double stampS{0.0};
    double controlS{0.0};
};

/// 由适配器在确认图像为常规非符号链接文件后计算的 SHA-256（十六进制）；文件缺失/非法时为 nullopt。
struct ScreenImageDigests {
    std::optional<std::string> frontSha256;
    std::optional<std::string> overlaySha256;
};

struct ScreenReviewResult {
    std::string scene{"unknown"};
    double similarity{0.0};
    double delayMs{0.0};
};

/// 旧 recorded_screens 的纯数据构建：校验帧号唯一，按 round(t,6) 建 loop 周期表，查 returned 的 cutoff。
/// 帧号重复或 returned 无对应周期时抛 std::invalid_argument（旧 ValueError/KeyError）。
[[nodiscard]] ScreenEvidence buildScreenEvidence(const std::vector<ScreenRecord>& records,
                                                 const std::vector<std::pair<double, std::int64_t>>& cycles,
                                                 double returnedS);

/// 旧 screen_result 的纯核验：帧/曝光戳匹配、周期单调时钟顺序、ready 不得晚于 cutoff、ready-control<=150 ms、
/// 原图与叠图 SHA-256 必须各自等于记录值；仅接受画面内 640x480、同 kind/side、0<score<=1 的检测框。
/// 任何一项不满足返回 nullopt（旧 None）；图像文件读取/哈希计算在适配器，禁止用伪造摘要绕过。
[[nodiscard]] std::optional<ScreenReviewResult> evaluateScreenSample(
    const ScreenEvidence& evidence, const ScreenSample& sample, const std::string& kind,
    const std::string& side, const ScreenImageDigests& imageDigests);

}  // namespace boomBirds::evaluation
