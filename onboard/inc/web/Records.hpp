#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "web/Json.hpp"

namespace boomBirds::web {

/// 记录/文件层错误，携带旧 server 的 HTTP 语义状态码：
/// 404 航次或文件不存在；400 请求参数错误；500 本机文件不可用。
class StationError : public std::runtime_error {
public:
    StationError(int status, const std::string& message);
    int status() const;
private:
    int status_;
};

/// 与旧 records.regular(path) 一致：必须是普通文件，且路径自身规范化后等于 realpath（拒绝任意层符号链接）。
bool isRegularLocalFile(const std::filesystem::path& path);

/// 读取文本，等价旧 read_text：非普通文件返回空串；UTF-8 非法字节替换为 U+FFFD；单文件上限 64 MiB。
std::string readTextLocal(const std::filesystem::path& path);

/// 旧 records.scalar：TEXT 字段保留字符串；movers/ego_path 解析 JSON 数组；空值 -> null；
/// 数值直接量按整数/浮点区分（1.0 -> 1，-inf/NaN -> null），非数值回退字符串。
Json scalarValue(const std::string& key, const std::string& value);

struct RowsResult {
    std::size_t offset{0};
    std::vector<Json> rows;
};

/// 旧 records.read_rows：CSV 每行一个样本；未以换行结尾的尾记录忽略；offset 越界重设为 0；
/// 列数不匹配的行跳过；去掉 run_path 列。
RowsResult readRows(const std::filesystem::path& path, std::size_t offset = 0);

/// 旧 records.score：summary.csv 中 id == source 的首行，无则空对象。
Json scoreRow(const std::filesystem::path& path, const std::string& source);

struct TrackSample {
    std::int64_t count{0};
    Json time;
};

/// 旧 records.track_sample：解析 tracks_XXXX.json；count 必须为非负整数。失败抛 StationError(400)。
TrackSample trackSample(const std::filesystem::path& path);

struct PlateOverlay {
    std::map<std::int64_t, std::vector<std::string>> labels;
    std::map<std::int64_t, Json> records;
};

/// 旧 records.overlay_labels：逐行解析 plates.jsonl；忽略录制中的半行/非法条目。
PlateOverlay readPlateOverlay(const std::filesystem::path& path);

/// 旧 records.plate_boxes：stamp 与 VIO 同帧时间差 <=1e-6 且框在 640x480 内才返回数组，
/// 元素为 [x,y,w,h,side|null]；任一条不满足返回 nullopt（旧 None）。
std::optional<Json> plateBoxes(const Json& record, const Json* trackTime);

/// 旧 records.events：优先 folder/events.json 的列表；否则从 flight_log 解析 "t event detail" 行。
std::vector<Json> eventsFor(const std::filesystem::path& folder, const std::string& flightLog);

/// 旧 jobs.Station 的只读记录部分（旧 rmuc2027_station/jobs.py 中 info/runs/run/item/active）。
/// 不启动子进程、不创建目录、不写文件、不发送任何控制；旧 active 锁检测只读兼容。
class RecordStore {
public:
    explicit RecordStore(const std::filesystem::path& batch);

    const std::filesystem::path& batch() const { return batch_; }

    /// 固定复飞预设：F1..F6（high）、E1..E6（release）。
    static bool isFixedPlanId(const std::string& name);
    /// 运行中/历史航次 ID 格式：live-YYYYMMDD-HHMMSS-(F1..F6|E1..E6|WP)-8位小写hex。
    static bool isLiveId(const std::string& name, std::string* source = nullptr);
    static std::string fixedPlanGroup(const std::string& name);

    /// 旧 Station.active：tests jobs/active 上的共享 flock；被旧运行时独占时返回其中的航次 ID。
    std::optional<std::string> active() const;

    /// GET /api/runs：{runs, active, token}。
    Json runs(const std::string& token) const;

    /// GET /api/run/<name>?after=N：记录增量、图像清单、事件与状态推断。
    Json run(const std::string& name, std::size_t after) const;

    /// GET /api/flat/<id>/live：空地只读记录（live.json/frames.jsonl/front.jpg），无仿真进程。
    Json flatLive(const std::string& id) const;
    /// GET /api/flat/<id>/(world.sdf|front.jpg)：返回已校验的普通文件路径。
    std::filesystem::path flatFile(const std::string& id, const std::string& fileName) const;
    /// GET /api/image/<name>/<file>：返回已校验的普通文件路径。
    std::filesystem::path imageFile(const std::string& name, const std::string& fileName) const;
    /// GET /api/plans：固定复飞预设清单（只读元信息；旧前端无此端点的扩展）。
    Json fixedPlans() const;

private:
    struct Item {
        std::string source;
        std::filesystem::path group;
        bool live{false};
    };
    struct Info {
        Json item;
        std::vector<Json> changes;
    };

    Item itemFor(const std::string& name) const;
    Info info(const std::string& name, const std::optional<std::string>& activeName) const;

    std::filesystem::path batch_;
    std::filesystem::path jobs_;
};

/// 旧 server.TYPES 的 Content-Type 映射；未知扩展名返回空串（调用方按 404 处理）。
std::string contentTypeForPath(const std::string& path);

/// 旧 server.IMAGE 正则的等价匹配：识别图像文件名并返回所属类别与帧号。
struct ImageNameMatch {
    std::string kind;
    std::int64_t frame{0};
};
std::optional<ImageNameMatch> matchImageName(const std::string& fileName);

}  // namespace boomBirds::web
