#include "web/Records.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <functional>
#include <set>
#include <string>
#include <string_view>
#include <sys/file.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>

namespace boomBirds::web {
namespace {

constexpr std::uintmax_t kMaxRecordFileBytes = 64U * 1024U * 1024U;

std::string trimAscii(std::string value) {
    const auto notSpace = [](unsigned char c) {
        return c != ' ' && c != '\t' && c != '\n' && c != '\r' && c != '\v' && c != '\f';
    };
    value.erase(value.begin(), std::find_if(value.begin(), value.end(), notSpace));
    value.erase(std::find_if(value.rbegin(), value.rend(), notSpace).base(), value.end());
    return value;
}

std::string trimRightAscii(std::string value) {
    while (!value.empty()) {
        const unsigned char c = static_cast<unsigned char>(value.back());
        if (c == ' ' || c == '\t' || c == '\n' || c == '\r' || c == '\v' || c == '\f') {
            value.pop_back();
        } else {
            break;
        }
    }
    return value;
}

bool isTruthyJson(const Json& value) {
    if (value.isNull()) return false;
    if (value.isBool()) return value.boolValue();
    if (value.isInteger()) return value.integerValue() != 0;
    if (value.isFloat()) return value.numberValue() != 0.0;
    if (value.isString()) return !value.stringValue().empty();
    if (value.isArray()) return !value.arrayItems().empty();
    if (value.isObject()) return !value.members().empty();
    return false;
}

std::string displayText(const Json& value) {
    if (value.isString()) return value.stringValue();
    if (value.isInteger()) return std::to_string(value.integerValue());
    if (value.isFloat()) {
        try {
            return formatJsonFloat(value.numberValue());
        } catch (const JsonError&) {
            return "nan";
        }
    }
    if (value.isNull()) return "None";
    if (value.isBool()) return value.boolValue() ? "True" : "False";
    return dumpJson(value);
}

/// 把任意字节串按 UTF-8 替换语义清洗：非法序列/截断序列替换为 U+FFFD（旧 read_text(errors='replace')）。
std::string sanitizeUtf8(const std::string& input) {
    static constexpr char kReplacement[] = "\xEF\xBF\xBD";
    std::string out;
    out.reserve(input.size());
    std::size_t index = 0;
    const std::size_t size = input.size();
    while (index < size) {
        const unsigned char lead = static_cast<unsigned char>(input[index]);
        if (lead < 0x80U) {
            out.push_back(static_cast<char>(lead));
            ++index;
            continue;
        }
        std::size_t length = 0;
        unsigned char secondMin = 0x80U;
        unsigned char secondMax = 0xBFU;
        if (lead >= 0xC2U && lead <= 0xDFU) {
            length = 2;
        } else if (lead == 0xE0U) {
            length = 3;
            secondMin = 0xA0U;
        } else if (lead >= 0xE1U && lead <= 0xECU) {
            length = 3;
        } else if (lead == 0xEDU) {
            length = 3;
            secondMax = 0x9FU;
        } else if (lead >= 0xEEU && lead <= 0xEFU) {
            length = 3;
        } else if (lead == 0xF0U) {
            length = 4;
            secondMin = 0x90U;
        } else if (lead >= 0xF1U && lead <= 0xF3U) {
            length = 4;
        } else if (lead == 0xF4U) {
            length = 4;
            secondMax = 0x8FU;
        }
        bool valid = length != 0 && index + length <= size;
        if (valid) {
            const unsigned char second = static_cast<unsigned char>(input[index + 1]);
            valid = second >= secondMin && second <= secondMax;
            for (std::size_t offset = 2; valid && offset < length; ++offset) {
                const unsigned char continuation = static_cast<unsigned char>(input[index + offset]);
                valid = continuation >= 0x80U && continuation <= 0xBFU;
            }
        }
        if (valid) {
            out.append(input, index, length);
            index += length;
        } else {
            out.append(kReplacement, 3);
            ++index;
        }
    }
    return out;
}

std::vector<std::string> splitLinesKeepNewline(const std::string& text) {
    std::vector<std::string> lines;
    std::size_t start = 0;
    while (start < text.size()) {
        const std::size_t end = text.find('\n', start);
        if (end == std::string::npos) {
            lines.push_back(text.substr(start));
            break;
        }
        lines.push_back(text.substr(start, end - start + 1));
        start = end + 1;
    }
    return lines;
}

std::string stripLineEnding(std::string line) {
    if (!line.empty() && line.back() == '\n') {
        line.pop_back();
    }
    if (!line.empty() && line.back() == '\r') {
        line.pop_back();
    }
    return line;
}

std::vector<std::string> parseCsvLine(const std::string& line) {
    std::vector<std::string> fields;
    std::string field;
    bool inQuotes = false;
    for (std::size_t index = 0; index < line.size(); ++index) {
        const char c = line[index];
        if (inQuotes) {
            if (c == '"') {
                if (index + 1 < line.size() && line[index + 1] == '"') {
                    field.push_back('"');
                    ++index;
                } else {
                    inQuotes = false;
                }
            } else {
                field.push_back(c);
            }
        } else if (c == ',') {
            fields.push_back(field);
            field.clear();
        } else if (c == '"' && field.empty()) {
            inQuotes = true;
        } else {
            field.push_back(c);
        }
    }
    fields.push_back(field);
    return fields;
}

bool parseLogEvent(const std::string& line, Json& output) {
    const std::size_t size = line.size();
    const auto isDigit = [](char c) { return c >= '0' && c <= '9'; };
    const auto isSpace = [](char c) {
        return c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\v' || c == '\f';
    };
    std::size_t index = 0;
    const std::size_t intStart = index;
    while (index < size && isDigit(line[index])) ++index;
    if (index == intStart || index >= size || line[index] != '.') return false;
    ++index;
    const std::size_t fracStart = index;
    while (index < size && isDigit(line[index])) ++index;
    if (index == fracStart) return false;
    const std::string stampText = line.substr(0, index);
    char* parseEnd = nullptr;
    const double stamp = std::strtod(stampText.c_str(), &parseEnd);
    if (parseEnd != stampText.c_str() + stampText.size() || !std::isfinite(stamp)) return false;
    const std::size_t wsStart = index;
    while (index < size && isSpace(line[index])) ++index;
    if (index == wsStart || index >= size) return false;
    const std::size_t eventStart = index;
    while (index < size && ((line[index] >= 'a' && line[index] <= 'z') || line[index] == '_')) ++index;
    if (index == eventStart) return false;
    const std::string event = line.substr(eventStart, index - eventStart);
    const std::size_t ws2Start = index;
    while (index < size && isSpace(line[index])) ++index;
    if (index == ws2Start) return false;
    const std::size_t detailStart = index;
    while (index < size && ((line[index] >= 'a' && line[index] <= 'z') ||
                            (line[index] >= '0' && line[index] <= '9') || line[index] == '_')) {
        ++index;
    }
    if (index != size) return false;
    const std::string detail = line.substr(detailStart, index - detailStart);
    output = Json::array({Json(stamp), Json(event), Json(detail)});
    return true;
}

bool isLowerHex(const std::string& text) {
    for (const char c : text) {
        if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f'))) return false;
    }
    return true;
}

bool isLowerHex24(const std::string& text) {
    return text.size() == 24 && isLowerHex(text);
}

bool isAllDigits(const std::string& text, std::size_t begin, std::size_t count) {
    if (begin + count > text.size()) return false;
    for (std::size_t index = begin; index < begin + count; ++index) {
        if (text[index] < '0' || text[index] > '9') return false;
    }
    return true;
}

std::string lowercaseAscii(std::string value) {
    for (char& c : value) {
        if (c >= 'A' && c <= 'Z') c = static_cast<char>(c - 'A' + 'a');
    }
    return value;
}

}  // namespace

StationError::StationError(int status, const std::string& message) : std::runtime_error(message), status_(status) {}

int StationError::status() const { return status_; }

bool isRegularLocalFile(const std::filesystem::path& path) {
    std::error_code error;
    if (!std::filesystem::is_regular_file(path, error) || error) {
        return false;
    }
    const std::filesystem::file_status status = std::filesystem::symlink_status(path, error);
    if (error || !std::filesystem::is_regular_file(status)) {
        return false;
    }
    const std::filesystem::path canonical = std::filesystem::canonical(path, error);
    if (error) {
        return false;
    }
    return canonical == path.lexically_normal();
}

std::string readTextLocal(const std::filesystem::path& path) {
    if (!isRegularLocalFile(path)) {
        return {};
    }
    std::error_code error;
    const std::uintmax_t size = std::filesystem::file_size(path, error);
    if (error) {
        return {};
    }
    if (size > kMaxRecordFileBytes) {
        throw StationError(500, "记录文件超过读取上限");
    }
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return {};
    }
    std::string data(static_cast<std::size_t>(size), '\0');
    if (!data.empty()) {
        input.read(data.data(), static_cast<std::streamsize>(data.size()));
        if (!input) {
            data.resize(static_cast<std::size_t>(input.gcount()));
        }
    }
    return sanitizeUtf8(data);
}

Json scalarValue(const std::string& key, const std::string& value) {
    if (key == "movers" || key == "ego_path") {
        if (value.empty()) {
            return Json::makeArray();
        }
        try {
            return parseJson(value);
        } catch (const JsonError&) {
            throw StationError(400, "请求参数错误");
        }
    }
    static const std::set<std::string> kTextKeys = {
        "id", "stage", "lk_reason", "tag_ids", "visible_ids", "target_ids", "team",
        "observation_side", "observation_mode", "observation_scene", "observation_note",
        "ulog_sha256", "pose_sha256",
    };
    if (kTextKeys.count(key) != 0U) {
        return Json(value);
    }
    if (value.empty()) {
        return Json(nullptr);
    }
    const std::string trimmed = trimAscii(value);
    if (!trimmed.empty()) {
        errno = 0;
        char* end = nullptr;
        const double parsed = std::strtod(trimmed.c_str(), &end);
        if (end == trimmed.c_str() + trimmed.size()) {
            if (std::isfinite(parsed)) {
                if (parsed == std::floor(parsed) && parsed >= -9223372036854775808.0 &&
                    parsed < 9223372036854775808.0) {
                    return Json(static_cast<std::int64_t>(parsed));
                }
                return Json(parsed);
            }
            // 旧 Python float('nan'/'inf') 后 isfinite 为假 -> None。
            return Json(nullptr);
        }
    }
    return Json(value);
}

RowsResult readRows(const std::filesystem::path& path, std::size_t offset) {
    const std::string text = readTextLocal(path);
    std::vector<std::string> lines = splitLinesKeepNewline(text);
    if (!lines.empty() && lines.back().back() != '\n') {
        lines.pop_back();
    }
    RowsResult result;
    if (lines.empty()) {
        return result;
    }
    if (offset > lines.size() - 1) {
        offset = 0;
    }
    result.offset = offset;
    const std::vector<std::string> header = parseCsvLine(stripLineEnding(lines[0]));
    for (std::size_t index = 1 + offset; index < lines.size(); ++index) {
        const std::string line = stripLineEnding(lines[index]);
        if (line.empty()) {
            continue;
        }
        const std::vector<std::string> fields = parseCsvLine(line);
        if (fields.size() != header.size()) {
            continue;
        }
        Json row = Json::makeObject();
        for (std::size_t column = 0; column < header.size(); ++column) {
            const std::string& key = header[column];
            if (key.empty() || key == "run_path") {
                continue;
            }
            row.set(key, scalarValue(key, fields[column]));
        }
        result.rows.push_back(std::move(row));
    }
    return result;
}

Json scoreRow(const std::filesystem::path& path, const std::string& source) {
    const RowsResult rows = readRows(path, 0);
    for (const Json& row : rows.rows) {
        const Json* id = row.find("id");
        if (id != nullptr && id->isString() && id->stringValue() == source) {
            return row;
        }
    }
    return Json::makeObject();
}

TrackSample trackSample(const std::filesystem::path& path) {
    const std::string text = readTextLocal(path);
    Json meta;
    try {
        meta = parseJson(text);
    } catch (const JsonError&) {
        throw StationError(400, "请求参数错误");
    }
    if (!meta.isObject()) {
        throw StationError(400, "请求参数错误");
    }
    const Json* count = meta.find("count");
    if (count == nullptr || !count->isInteger() || count->integerValue() < 0) {
        throw StationError(400, "请求参数错误");
    }
    TrackSample sample;
    sample.count = count->integerValue();
    const Json* time = meta.find("t");
    sample.time = time != nullptr ? *time : Json(nullptr);
    return sample;
}

PlateOverlay readPlateOverlay(const std::filesystem::path& path) {
    PlateOverlay result;
    const std::string text = readTextLocal(path);
    std::size_t start = 0;
    while (start <= text.size()) {
        const std::size_t end = text.find('\n', start);
        std::string line = end == std::string::npos ? text.substr(start) : text.substr(start, end - start);
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (!line.empty()) {
            try {
                const Json item = parseJson(line);
                if (item.isObject()) {
                    const Json* frameValue = item.find("frame");
                    const Json* detectionsValue = item.find("detections");
                    if (frameValue != nullptr && frameValue->isInteger() && frameValue->integerValue() > 0 &&
                        detectionsValue != nullptr && detectionsValue->isArray()) {
                        std::vector<std::string> labels;
                        bool valid = true;
                        for (const Json& detection : detectionsValue->arrayItems()) {
                            if (!detection.isObject()) {
                                valid = false;
                                break;
                            }
                            const Json* kind = detection.find("kind");
                            if (kind == nullptr || !kind->isString()) {
                                valid = false;
                                break;
                            }
                            const std::string& name = kind->stringValue();
                            if (name != "outpost" && name != "base") {
                                valid = false;
                                break;
                            }
                            labels.push_back(name);
                        }
                        if (valid) {
                            result.labels[frameValue->integerValue()] = labels;
                            result.records[frameValue->integerValue()] = item;
                        }
                    }
                }
            } catch (const JsonError&) {
                // 录制中可能只写了半行；与旧实现一致跳过。
            }
        }
        if (end == std::string::npos) {
            break;
        }
        start = end + 1;
    }
    return result;
}

std::optional<Json> plateBoxes(const Json& record, const Json* trackTime) {
    if (!record.isObject() || trackTime == nullptr || !trackTime->isNumber() ||
        !std::isfinite(trackTime->numberValue())) {
        return std::nullopt;
    }
    const Json* stampValue = record.find("stamp");
    if (stampValue == nullptr || !stampValue->isNumber() || !std::isfinite(stampValue->numberValue())) {
        return std::nullopt;
    }
    if (std::abs(stampValue->numberValue() - trackTime->numberValue()) > 1.0e-6) {
        return std::nullopt;
    }
    const Json* detections = record.find("detections");
    if (detections == nullptr || !detections->isArray()) {
        return std::nullopt;
    }
    Json boxes = Json::makeArray();
    for (const Json& object : detections->arrayItems()) {
        if (!object.isObject()) {
            return std::nullopt;
        }
        const Json* box = object.find("box");
        if (box == nullptr || !box->isArray() || box->arrayItems().size() != 4) {
            return std::nullopt;
        }
        double values[4] = {0.0, 0.0, 0.0, 0.0};
        for (std::size_t index = 0; index < 4; ++index) {
            const Json& coordinate = box->arrayItems()[index];
            if (!coordinate.isNumber() || !std::isfinite(coordinate.numberValue())) {
                return std::nullopt;
            }
            values[index] = coordinate.numberValue();
        }
        const double x = values[0];
        const double y = values[1];
        const double width = values[2];
        const double height = values[3];
        if (!(0.0 <= x && x < x + width && x + width <= 640.0)) {
            return std::nullopt;
        }
        if (!(0.0 <= y && y < y + height && y + height <= 480.0)) {
            return std::nullopt;
        }
        Json boxArray = Json::makeArray();
        for (const Json& coordinate : box->arrayItems()) {
            boxArray.push(coordinate);
        }
        const Json* side = object.find("side");
        if (side != nullptr && side->isString() &&
            (side->stringValue() == "red" || side->stringValue() == "blue")) {
            boxArray.push(*side);
        } else {
            boxArray.push(Json(nullptr));
        }
        boxes.push(std::move(boxArray));
    }
    return boxes;
}

std::vector<Json> eventsFor(const std::filesystem::path& folder, const std::string& flightLog) {
    const std::filesystem::path eventsPath = folder / "events.json";
    if (isRegularLocalFile(eventsPath)) {
        const std::string text = readTextLocal(eventsPath);
        Json parsed;
        bool parsedOk = true;
        try {
            parsed = parseJson(text);
        } catch (const JsonError&) {
            parsedOk = false;
        }
        if (parsedOk && parsed.isArray()) {
            std::vector<Json> changes;
            for (const Json& entry : parsed.arrayItems()) {
                if (!entry.isArray() || entry.arrayItems().size() < 2 || entry.arrayItems().size() > 4) {
                    continue;
                }
                const Json& stamp = entry.arrayItems()[0];
                const Json& event = entry.arrayItems()[1];
                if (!stamp.isNumber() || !std::isfinite(stamp.numberValue()) || !event.isString()) {
                    continue;
                }
                bool restValid = true;
                for (std::size_t index = 2; index < entry.arrayItems().size(); ++index) {
                    const Json& value = entry.arrayItems()[index];
                    if (!(value.isString() || value.isNumber() || value.isNull())) {
                        restValid = false;
                        break;
                    }
                }
                if (restValid) {
                    changes.push_back(entry);
                }
            }
            return changes;
        }
    }
    std::vector<Json> changes;
    std::size_t start = 0;
    while (start < flightLog.size()) {
        const std::size_t end = flightLog.find('\n', start);
        std::string line = end == std::string::npos ? flightLog.substr(start) : flightLog.substr(start, end - start);
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        Json parsed;
        if (parseLogEvent(line, parsed)) {
            changes.push_back(std::move(parsed));
        }
        if (end == std::string::npos) {
            break;
        }
        start = end + 1;
    }
    return changes;
}

std::optional<ImageNameMatch> matchImageName(const std::string& fileName) {
    struct Pattern {
        const char* prefix;
        const char* extension;
    };
    static constexpr Pattern patterns[] = {
        {"front_", ".jpg"}, {"down_", ".jpg"}, {"tracks_", ".jpg"}, {"tags_", ".jpg"},
        {"plates_", ".jpg"}, {"flow_", ".png"}, {"vectors_", ".png"}, {"tof_", ".png"},
    };
    for (const Pattern& pattern : patterns) {
        const std::string prefix(pattern.prefix);
        const std::string extension(pattern.extension);
        if (fileName.size() <= prefix.size() + extension.size()) {
            continue;
        }
        if (fileName.compare(0, prefix.size(), prefix) != 0) {
            continue;
        }
        if (fileName.compare(fileName.size() - extension.size(), extension.size(), extension) != 0) {
            continue;
        }
        const std::size_t digits = fileName.size() - prefix.size() - extension.size();
        if (digits < 4 || digits > 7) {
            continue;
        }
        std::int64_t frame = 0;
        bool ok = true;
        for (std::size_t index = prefix.size(); index < prefix.size() + digits; ++index) {
            const char c = fileName[index];
            if (c < '0' || c > '9') {
                ok = false;
                break;
            }
            frame = frame * 10 + (c - '0');
        }
        if (!ok) {
            continue;
        }
        return ImageNameMatch{prefix.substr(0, prefix.size() - 1), frame};
    }
    return std::nullopt;
}

std::string contentTypeForPath(const std::string& path) {
    const std::size_t dot = path.find_last_of('.');
    if (dot == std::string::npos) {
        return {};
    }
    const std::string extension = lowercaseAscii(path.substr(dot));
    static const std::pair<const char*, const char*> kTypes[] = {
        {".html", "text/html; charset=utf-8"},
        {".css", "text/css"},
        {".js", "text/javascript"},
        {".mjs", "text/javascript"},
        {".json", "application/json"},
        {".bin", "application/octet-stream"},
        {".jpg", "image/jpeg"},
        {".jpeg", "image/jpeg"},
        {".webp", "image/webp"},
        {".png", "image/png"},
        {".svg", "image/svg+xml"},
        {".ico", "image/x-icon"},
        {".glb", "model/gltf-binary"},
        {".sdf", "application/octet-stream"},
        {".woff2", "font/woff2"},
    };
    for (const auto& entry : kTypes) {
        if (extension == entry.first) {
            return entry.second;
        }
    }
    return {};
}

RecordStore::RecordStore(const std::filesystem::path& batch) {
    std::error_code error;
    const std::filesystem::path canonical = std::filesystem::canonical(batch, error);
    if (error || !std::filesystem::is_directory(canonical, error) || error) {
        throw std::invalid_argument("batch directory does not exist or is not a directory: " + batch.string());
    }
    batch_ = canonical;
    jobs_ = batch_ / "station-api";
}

bool RecordStore::isFixedPlanId(const std::string& name) {
    return name.size() == 2 && (name[0] == 'F' || name[0] == 'E') && name[1] >= '1' && name[1] <= '6';
}

bool RecordStore::isLiveId(const std::string& name, std::string* source) {
    if (name.size() != 5 + 8 + 1 + 6 + 1 + 2 + 1 + 8) {
        return false;
    }
    if (name.compare(0, 5, "live-") != 0) {
        return false;
    }
    std::size_t index = 5;
    if (!isAllDigits(name, index, 8)) return false;
    index += 8;
    if (name[index] != '-') return false;
    ++index;
    if (!isAllDigits(name, index, 6)) return false;
    index += 6;
    if (name[index] != '-') return false;
    ++index;
    const std::string captured = name.substr(index, 2);
    index += 2;
    const bool sourceOk = captured == "WP" ||
                          ((captured[0] == 'F' || captured[0] == 'E') && captured[1] >= '1' && captured[1] <= '6');
    if (!sourceOk) return false;
    if (name[index] != '-') return false;
    ++index;
    if (name.size() - index != 8 || !isLowerHex(name.substr(index))) return false;
    if (source != nullptr) *source = captured;
    return true;
}

std::string RecordStore::fixedPlanGroup(const std::string& name) {
    if (!isFixedPlanId(name)) {
        throw StationError(400, "请求参数错误");
    }
    return name[0] == 'F' ? "high" : "release";
}

std::optional<std::string> RecordStore::active() const {
    const std::filesystem::path path = jobs_ / "active";
    if (!isRegularLocalFile(path)) {
        return std::nullopt;
    }
    const int fd = ::open(path.c_str(), O_RDONLY | O_NOFOLLOW | O_CLOEXEC);
    if (fd < 0) {
        return std::nullopt;
    }
    struct stat info {};
    if (::fstat(fd, &info) != 0 || !S_ISREG(info.st_mode)) {
        ::close(fd);
        return std::nullopt;
    }
    if (::flock(fd, LOCK_SH | LOCK_NB) == 0) {
        ::flock(fd, LOCK_UN);
        ::close(fd);
        return std::nullopt;
    }
    if (errno != EWOULDBLOCK && errno != EAGAIN) {
        ::close(fd);
        return std::nullopt;
    }
    char buffer[256];
    const ssize_t count = ::pread(fd, buffer, sizeof(buffer), 0);
    ::close(fd);
    if (count <= 0) {
        return std::nullopt;
    }
    const std::string content = trimAscii(std::string(buffer, static_cast<std::size_t>(count)));
    if (isLiveId(content)) {
        return content;
    }
    return std::nullopt;
}

RecordStore::Item RecordStore::itemFor(const std::string& name) const {
    if (isFixedPlanId(name)) {
        return Item{name, batch_ / fixedPlanGroup(name), false};
    }
    std::string source;
    if (isLiveId(name, &source) && isRegularLocalFile(jobs_ / (name + ".log"))) {
        return Item{source, batch_ / ("rerun-web-" + name), true};
    }
    throw StationError(404, "航次或文件不存在");
}

RecordStore::Info RecordStore::info(const std::string& name, const std::optional<std::string>& activeName) const {
    const Item item = itemFor(name);
    const std::filesystem::path folder = item.group / item.source;
    const bool live = name != item.source;
    std::filesystem::path report = live ? (item.group / "score")
                                        : (batch_ / (item.source[0] == 'F' ? "high_scores" : "base_scores"));
    if (item.source == "WP" && isRegularLocalFile(item.group / "verified-score" / "summary.csv")) {
        report = item.group / "verified-score";
    }
    const Json summary = scoreRow(report / "summary.csv", item.source);
    const std::string flightLog = readTextLocal(item.group / (item.source + ".log"));
    std::vector<Json> changes = eventsFor(folder, flightLog);
    std::optional<std::string> end;
    if (!changes.empty()) {
        const Json& last = changes.back();
        if (last.isArray() && last.arrayItems().size() >= 2 && last.arrayItems()[1].isString()) {
            end = last.arrayItems()[1].stringValue();
        }
    }
    const std::string exitText = trimAscii(readTextLocal(jobs_ / (name + ".exit")));
    const bool exitBad = !exitText.empty() && exitText != "0";
    std::string state;
    if (activeName.has_value() && *activeName == name) {
        if (end.has_value() && (*end == "complete" || *end == "abort")) {
            state = "scoring";
        } else if (isRegularLocalFile(folder / "track.csv") &&
                   (end.has_value() || isRegularLocalFile(folder / "inputs.csv"))) {
            state = "running";
        } else {
            state = "starting";
        }
    } else if (live && (summary.size() == 0 || exitBad)) {
        state = "failed";
    } else {
        const Json* gradeError = summary.find("grade_error");
        const bool hasGradeError = gradeError != nullptr && isTruthyJson(*gradeError);
        if ((end.has_value() && *end == "abort") || hasGradeError) {
            state = "failed";
        } else if ((end.has_value() && *end == "complete") || summary.size() > 0) {
            state = "complete";
        } else {
            state = "failed";
        }
    }
    Json out = Json::makeObject();
    out.set("id", Json(name));
    out.set("source", Json(item.source));
    out.set("state", Json(state));
    out.set("summary", summary);
    out.set("mission", Json(nullptr));
    out.set("return_requested", Json(item.source == "WP" && isRegularLocalFile(folder / "return.request")));
    if (item.source == "WP") {
        bool ok = true;
        Json plan;
        try {
            plan = parseJson(readTextLocal(jobs_ / (name + ".json")));
        } catch (const JsonError&) {
            ok = false;
        }
        Json speed = Json(nullptr);
        Json gap = Json(nullptr);
        if (ok) {
            if (!plan.isObject()) {
                ok = false;
            } else {
                const Json* points = plan.find("points");
                const Json* fault = plan.find("fault");
                if (points == nullptr || !points->isArray() || points->arrayItems().empty() || fault == nullptr) {
                    ok = false;
                } else {
                    bool first = true;
                    double best = 0.0;
                    Json bestValue;
                    for (const Json& point : points->arrayItems()) {
                        if (!point.isObject()) {
                            ok = false;
                            break;
                        }
                        const Json* speedValue = point.find("speed");
                        if (speedValue == nullptr || !speedValue->isNumber() ||
                            !std::isfinite(speedValue->numberValue())) {
                            ok = false;
                            break;
                        }
                        if (first || speedValue->numberValue() > best) {
                            first = false;
                            best = speedValue->numberValue();
                            bestValue = *speedValue;
                        }
                    }
                    if (ok) {
                        speed = bestValue;
                        if (isTruthyJson(*fault)) {
                            const Json* gapValue = plan.find("gap");
                            if (gapValue == nullptr) {
                                ok = false;
                            } else {
                                gap = *gapValue;
                            }
                        } else {
                            gap = Json(0);
                        }
                    }
                }
            }
        }
        if (ok) {
            out.set("mission", plan);
            out.set("speed", speed);
            out.set("gap", gap);
            out.set("trigger", Json(nullptr));
        } else {
            out.set("state", Json("failed"));
            out.set("speed", Json(nullptr));
            out.set("gap", Json(nullptr));
            out.set("trigger", Json(nullptr));
        }
    }
    return Info{out, changes};
}

Json RecordStore::runs(const std::string& token) const {
    const std::optional<std::string> activeName = active();
    std::map<std::string, Json> plans;
    for (const char* group : {"high", "release"}) {
        const RowsResult rows = readRows(batch_ / group / "plan.csv", 0);
        for (const Json& row : rows.rows) {
            const Json* id = row.find("id");
            if (id != nullptr && id->isString()) {
                plans[id->stringValue()] = row;
            }
        }
    }
    std::vector<std::string> past;
    std::error_code error;
    if (std::filesystem::is_directory(jobs_, error) && !error) {
        std::filesystem::directory_iterator iterator(
            jobs_, std::filesystem::directory_options::skip_permission_denied, error);
        while (!error && iterator != std::filesystem::directory_iterator()) {
            const std::filesystem::directory_entry& entry = *iterator;
            const std::string filename = entry.path().filename().string();
            if (filename.size() > 4 && filename.compare(filename.size() - 4, 4, ".log") == 0) {
                const std::string stem = filename.substr(0, filename.size() - 4);
                if (isLiveId(stem) && isRegularLocalFile(entry.path())) {
                    past.push_back(stem);
                }
            }
            iterator.increment(error);
        }
    }
    std::sort(past.begin(), past.end(), std::greater<>());
    std::vector<std::string> names;
    for (const char* prefix : {"F", "E"}) {
        for (char digit = '1'; digit <= '6'; ++digit) {
            names.push_back(std::string(prefix) + digit);
        }
    }
    names.insert(names.end(), past.begin(), past.end());
    Json entries = Json::makeArray();
    for (const std::string& name : names) {
        Info infoResult = info(name, activeName);
        Json item = infoResult.item;
        if (item.at("source").stringValue() != "WP") {
            const std::string source = item.at("source").stringValue();
            const auto found = plans.find(source);
            for (const char* key : {"speed", "gap", "trigger"}) {
                if (found != plans.end()) {
                    const Json* value = found->second.find(key);
                    item.set(key, value != nullptr ? *value : Json(nullptr));
                } else {
                    item.set(key, Json(nullptr));
                }
            }
        }
        entries.push(std::move(item));
    }
    Json result = Json::makeObject();
    result.set("runs", entries);
    result.set("active", activeName.has_value() ? Json(*activeName) : Json(nullptr));
    result.set("token", Json(token));
    return result;
}

Json RecordStore::run(const std::string& name, std::size_t after) const {
    const Item itemInfo = itemFor(name);
    const std::filesystem::path folder = itemInfo.group / itemInfo.source;
    Info infoResult = info(name, active());
    Json item = infoResult.item;
    std::vector<Json> changes = infoResult.changes;
    const RowsResult rowsResult = readRows(folder / "track.csv", after);

    Json images = Json::makeObject();
    images.set("front", Json::makeArray());
    images.set("flow", Json::makeArray());
    images.set("down", Json::makeArray());
    std::map<std::int64_t, Json> trackTimes;
    PlateOverlay overlay;
    bool overlayLoaded = false;

    bool folderLocal = false;
    {
        std::error_code error;
        if (std::filesystem::is_directory(folder, error) && !error) {
            const std::filesystem::path canonical = std::filesystem::weakly_canonical(folder, error);
            folderLocal = !error && canonical == folder.lexically_normal();
        }
    }
    if (folderLocal) {
        if (itemInfo.source == "WP" &&
            (isRegularLocalFile(itemInfo.group / "screen.mode") ||
             isRegularLocalFile(folder / "plates.jsonl"))) {
            overlay = readPlateOverlay(folder / "plates.jsonl");
            overlayLoaded = true;
            images.set("plates", Json::makeArray());
        }
        std::error_code error;
        std::filesystem::directory_iterator iterator(
            folder, std::filesystem::directory_options::skip_permission_denied, error);
        if (error) {
            throw StationError(500, "本机文件或进程不可用");
        }
        while (iterator != std::filesystem::directory_iterator()) {
            if (error) {
                throw StationError(500, "本机文件或进程不可用");
            }
            const std::filesystem::directory_entry& entry = *iterator;
            const std::filesystem::path path = entry.path();
            const std::string filename = path.filename().string();
            const std::optional<ImageNameMatch> match = matchImageName(filename);
            if (match.has_value() && isRegularLocalFile(path)) {
                std::error_code sizeError;
                const std::uintmax_t size = std::filesystem::file_size(path, sizeError);
                if (!sizeError && size > 0) {
                    Json image = Json::array({Json(match->frame), Json("/api/image/" + name + "/" + filename)});
                    bool keep = true;
                    if (match->kind == "plates") {
                        const auto label = overlay.labels.find(match->frame);
                        if (label == overlay.labels.end()) {
                            keep = false;
                        } else {
                            Json labelArray = Json::makeArray();
                            for (const std::string& text : label->second) {
                                labelArray.push(Json(text));
                            }
                            image.push(std::move(labelArray));
                        }
                    } else if (match->kind == "tracks") {
                        const std::filesystem::path metadataPath =
                            path.parent_path() / (path.stem().string() + ".json");
                        try {
                            const TrackSample sample = trackSample(metadataPath);
                            trackTimes[match->frame] = sample.time;
                            image.push(Json(sample.count));
                        } catch (const StationError&) {
                            image.push(Json(nullptr));
                        } catch (const JsonError&) {
                            image.push(Json(nullptr));
                        }
                    }
                    if (keep) {
                        Json* target = images.find(match->kind);
                        if (target == nullptr) {
                            images.set(match->kind, Json::makeArray());
                            target = images.find(match->kind);
                        }
                        target->push(std::move(image));
                    }
                }
            }
            iterator.increment(error);
        }
    }

    if (overlayLoaded) {
        Json* plates = images.find("plates");
        if (plates != nullptr && plates->isArray()) {
            for (Json& photo : plates->arrayItems()) {
                if (!photo.isArray() || photo.arrayItems().empty() || !photo.arrayItems()[0].isInteger()) {
                    continue;
                }
                const std::int64_t frame = photo.arrayItems()[0].integerValue();
                const auto record = overlay.records.find(frame);
                const auto trackTime = trackTimes.find(frame);
                if (record == overlay.records.end() || trackTime == trackTimes.end()) {
                    continue;
                }
                const std::optional<Json> boxes = plateBoxes(record->second, &trackTime->second);
                if (boxes.has_value()) {
                    photo.push(*boxes);
                }
            }
        }
    }
    // 旧 run() 会对 tags_XXXX.jpg 叠加 down_view.deck_overlay（下视板面配准），
    // 该模块依赖未迁移的下视图像处理；旧实现同样在无配准结果时跳过附加字段。此处显式省略。

    for (Json::Member& member : images.members()) {
        if (!member.second.isArray()) {
            continue;
        }
        auto& values = member.second.arrayItems();
        std::stable_sort(values.begin(), values.end(), [](const Json& left, const Json& right) {
            if (left.isArray() && right.isArray() && !left.arrayItems().empty() && !right.arrayItems().empty()) {
                const Json& a = left.arrayItems()[0];
                const Json& b = right.arrayItems()[0];
                if (a.isNumber() && b.isNumber() && a.numberValue() != b.numberValue()) {
                    return a.numberValue() < b.numberValue();
                }
            }
            return dumpJson(left) < dumpJson(right);
        });
    }

    Json log = Json::makeArray();
    const std::size_t logStart = changes.size() > 10 ? changes.size() - 10 : 0;
    for (std::size_t index = logStart; index < changes.size(); ++index) {
        const Json& entry = changes[index];
        if (!entry.isArray() || entry.arrayItems().size() < 2 || !entry.arrayItems()[0].isNumber() ||
            !entry.arrayItems()[1].isString()) {
            continue;
        }
        char buffer[64];
        std::snprintf(buffer, sizeof(buffer), "%.3f", entry.arrayItems()[0].numberValue());
        std::string line(buffer);
        line += " ";
        line += entry.arrayItems()[1].stringValue();
        if (entry.arrayItems().size() >= 3) {
            line += " ";
            line += displayText(entry.arrayItems()[2]);
        }
        log.push(Json(trimRightAscii(std::move(line))));
    }

    const std::string state = item.at("state").stringValue();
    std::string message;
    if (state == "starting") {
        message = "正在检查仿真依赖并启动 Gazebo 和 PX4";
    } else if (state == "running") {
        message = "正在运行实时闭环";
    } else if (state == "scoring") {
        message = "正在复核 ULog 和机体净空";
    } else if (state == "complete") {
        message = "航次结束";
    } else {
        message = "航次失败，请检查本地仿真日志";
    }
    if (state == "failed" && name != itemInfo.source) {
        const std::string output = readTextLocal(jobs_ / (name + ".log"));
        if (output.find(".locks/px4-gazebo-") != std::string::npos) {
            message = "PX4 实例已被占用";
        } else if (output.find("checksum") != std::string::npos || output.find("FAILED") != std::string::npos) {
            message = "仿真依赖校验失败";
        }
    }
    if (log.size() == 0) {
        log.push(Json("核对场景与程序校验值"));
        const Json* mission = item.find("mission");
        if (itemInfo.source == "WP" && mission != nullptr && mission->isObject()) {
            const Json* points = mission->find("points");
            if (points != nullptr && points->isArray()) {
                log.push(Json("已载入 " + std::to_string(points->arrayItems().size()) + " 个航点"));
            }
        } else if (isRegularLocalFile(itemInfo.group / "plan.csv")) {
            log.push(Json("已载入东线航次 " + itemInfo.source));
        }
        if (isRegularLocalFile(folder / "physics.sdf")) {
            log.push(Json("已载入四机位与 175 g 机体"));
        }
        const std::string boot = readTextLocal(folder / "px4.log");
        if (!boot.empty()) {
            log.push(Json("PX4 SITL 已启动"));
        }
        if (boot.find("Startup script returned successfully") != std::string::npos) {
            log.push(Json("PX4 已完成初始化"));
        }
        if (boot.find("Armed by external command") != std::string::npos) {
            log.push(Json("PX4 已解锁"));
        }
    }

    if (itemInfo.source == "WP" && isRegularLocalFile(folder / "field.json")) {
        try {
            const Json field = parseJson(readTextLocal(folder / "field.json"));
            item.set("field", field);
        } catch (const JsonError&) {
            // 旧实现对损坏的 field.json 静默忽略，不影响回放记录读取。
        }
    }

    Json result = item;
    result.set("offset", Json(static_cast<std::int64_t>(rowsResult.offset)));
    result.set("next", Json(static_cast<std::int64_t>(rowsResult.offset + rowsResult.rows.size())));
    Json rows = Json::makeArray();
    for (const Json& row : rowsResult.rows) {
        rows.push(row);
    }
    result.set("rows", rows);
    result.set("images", images);
    Json eventsArray = Json::makeArray();
    for (const Json& change : changes) {
        eventsArray.push(change);
    }
    result.set("events", eventsArray);
    result.set("message", Json(message));
    result.set("log", log);
    return result;
}

Json RecordStore::flatLive(const std::string& id) const {
    if (!isLowerHex24(id)) {
        throw StationError(400, "空地任务编号无效");
    }
    const std::filesystem::path root = batch_ / "flat-runs" / id;
    if (!isRegularLocalFile(root / "plan.json")) {
        throw StationError(404, "航次或文件不存在");
    }
    Json result = Json::makeObject();
    result.set("state", Json("starting"));
    result.set("frames", Json::makeArray());
    result.set("message", Json("准备启动仿真"));
    result.set("observed_s", Json(0));
    if (isRegularLocalFile(root / "live.json")) {
        Json live;
        try {
            live = parseJson(readTextLocal(root / "live.json"));
        } catch (const JsonError&) {
            throw StationError(400, "请求参数错误");
        }
        if (!live.isObject()) {
            throw StationError(400, "请求参数错误");
        }
        for (const Json::Member& member : live.members()) {
            result.set(member.first, member.second);
        }
    }
    std::error_code error;
    const bool hasExit = std::filesystem::exists(root / "exit", error) && !error;
    if (hasExit) {
        const Json* stateValue = result.find("state");
        const bool finalState = stateValue != nullptr && stateValue->isString() &&
                                (stateValue->stringValue() == "complete" || stateValue->stringValue() == "failed");
        if (!finalState) {
            result.set("state", Json("failed"));
            result.set("message", Json("仿真进程退出，请检查 flight.log"));
        }
    }
    if (isRegularLocalFile(root / "frames.jsonl")) {
        const std::string text = readTextLocal(root / "frames.jsonl");
        Json frames = Json::makeArray();
        std::size_t start = 0;
        while (start < text.size()) {
            const std::size_t end = text.find('\n', start);
            if (end == std::string::npos) {
                break;
            }
            std::string line = text.substr(start, end - start + 1);
            start = end + 1;
            if (line.empty() || line.back() != '\n') {
                continue;
            }
            line.pop_back();
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            try {
                frames.push(parseJson(line));
            } catch (const JsonError&) {
                throw StationError(400, "请求参数错误");
            }
        }
        result.set("frames", frames);
    }
    result.set("front", Json(isRegularLocalFile(root / "front.jpg")));
    return result;
}

std::filesystem::path RecordStore::flatFile(const std::string& id, const std::string& fileName) const {
    if (!isLowerHex24(id)) {
        throw StationError(400, "空地任务编号无效");
    }
    if (fileName != "world.sdf" && fileName != "front.jpg") {
        throw StationError(404, "航次或文件不存在");
    }
    const std::filesystem::path root = batch_ / "flat-runs" / id;
    if (!isRegularLocalFile(root / "plan.json")) {
        throw StationError(404, "航次或文件不存在");
    }
    const std::filesystem::path path = root / fileName;
    if (!isRegularLocalFile(path)) {
        throw StationError(404, "航次或文件不存在");
    }
    return path;
}

std::filesystem::path RecordStore::imageFile(const std::string& name, const std::string& fileName) const {
    if (!matchImageName(fileName).has_value()) {
        throw StationError(404, "航次或文件不存在");
    }
    const Item item = itemFor(name);
    const std::filesystem::path path = item.group / item.source / fileName;
    if (!isRegularLocalFile(path)) {
        throw StationError(404, "航次或文件不存在");
    }
    return path;
}

Json RecordStore::fixedPlans() const {
    Json plans = Json::makeArray();
    for (const char* prefix : {"F", "E"}) {
        for (char digit = '1'; digit <= '6'; ++digit) {
            const std::string id = std::string(prefix) + digit;
            plans.push(Json::object({
                {"id", Json(id)},
                {"group", Json(fixedPlanGroup(id))},
                {"has_plan_csv", Json(isRegularLocalFile(batch_ / fixedPlanGroup(id) / "plan.csv"))},
            }));
        }
    }
    return Json::object({{"plans", plans}});
}

}  // namespace boomBirds::web
