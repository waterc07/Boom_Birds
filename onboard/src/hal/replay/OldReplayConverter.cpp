#include "hal/replay/OldReplayConverter.hpp"

#include "hal/replay/ReplayEpochTimeline.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

#include "common/types/Geometry.hpp"

namespace boomBirds {
namespace {

using Path = std::filesystem::path;
using NodeMap = std::map<std::string, YAML::Node>;

/// 旧 px4Telemetry 对 PX4 四元数的范数容差（abs(norm-1) <= .01）。
constexpr double kLegacyAttitudeNormTolerance = 0.01;
/// 旧 FlightSession.checkStamp：同一 epoch 内相邻采样间隔上限 0.15 s；且 stamp 必须严格递增。
constexpr std::int64_t kLegacyMaxSensorGapNs = 150'000'000;
/// 旧 TofInput._observe：0 <= control - tof_stamp <= 0.2 s。
constexpr std::int64_t kLegacyMaxTofAgeNs = 200'000'000;
/// RuntimeTime 为 int64 纳秒；限制秒值范围避免 fromSeconds 静默归零/溢出。
constexpr double kMaxRepresentableSeconds = 9.0e9;
constexpr std::size_t kLegacyImuHistoryLimit = 200;
constexpr double kLegacyImuMaxGapS = 0.032;
constexpr double kLegacyDtMinS = 0.005;
constexpr double kLegacyDtMaxS = 0.15;
constexpr double kLegacyDistanceMaxM = 6.0;
constexpr std::size_t kMaxImagesBytes = 64 * 1024 * 1024;

struct RowContext {
    const std::string& source;
    std::size_t line;
};

[[noreturn]] void failRow(const RowContext& ctx, const std::string& field, const std::string& detail) {
    std::string message = "legacy replay error [file=" + ctx.source + "] [line=" + std::to_string(ctx.line) + "]";
    if (!field.empty()) {
        message += " [field=" + field + "]";
    }
    message += ": " + detail;
    throw OldReplayConversionError(message);
}

bool isStringNode(const YAML::Node& node) {
    return node && node.IsScalar() && node.Tag() == "!";
}

bool isNumberOrBoolNode(const YAML::Node& node) {
    return node && node.IsScalar() && node.Tag() == "?";
}

std::string readString(const YAML::Node& node, const RowContext& ctx, const std::string& field) {
    if (!isStringNode(node)) {
        failRow(ctx, field, "expected a JSON string");
    }
    return node.Scalar();
}

double readNumber(const YAML::Node& node, const RowContext& ctx, const std::string& field) {
    if (!isNumberOrBoolNode(node)) {
        failRow(ctx, field, "expected a number");
    }
    const std::string raw = node.Scalar();
    double value = 0.0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, std::chars_format::general);
    if (raw.empty() || result.ec != std::errc{} || result.ptr != end || !std::isfinite(value)) {
        failRow(ctx, field, "expected a finite number, got '" + raw + "'");
    }
    return value;
}

std::int64_t readInt64(const YAML::Node& node, const RowContext& ctx, const std::string& field) {
    if (!isNumberOrBoolNode(node)) {
        failRow(ctx, field, "expected an integer");
    }
    const std::string raw = node.Scalar();
    std::int64_t value = 0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, 10);
    if (raw.empty() || result.ec != std::errc{} || result.ptr != end) {
        failRow(ctx, field, "expected an integer, got '" + raw + "'");
    }
    return value;
}

std::uint64_t readUint64(const YAML::Node& node, const RowContext& ctx, const std::string& field) {
    if (!isNumberOrBoolNode(node)) {
        failRow(ctx, field, "expected an unsigned integer");
    }
    const std::string raw = node.Scalar();
    std::uint64_t value = 0;
    const char* const begin = raw.data();
    const char* const end = begin + raw.size();
    const auto result = std::from_chars(begin, end, value, 10);
    if (raw.empty() || result.ec != std::errc{} || result.ptr != end) {
        failRow(ctx, field, "expected an unsigned integer, got '" + raw + "'");
    }
    return value;
}

bool readBool(const YAML::Node& node, const RowContext& ctx, const std::string& field) {
    if (!isNumberOrBoolNode(node)) {
        failRow(ctx, field, "expected a boolean");
    }
    const std::string raw = node.Scalar();
    if (raw == "true") {
        return true;
    }
    if (raw == "false") {
        return false;
    }
    failRow(ctx, field, "expected boolean 'true' or 'false', got '" + raw + "'");
}

NodeMap readObject(const YAML::Node& node, const RowContext& ctx, const std::string& what) {
    if (!node || !node.IsMap()) {
        failRow(ctx, what, "expected a JSON object");
    }
    NodeMap fields;
    for (const auto& entry : node) {
        if (!entry.first.IsScalar() || entry.first.Tag() != "!") {
            failRow(ctx, what, "object keys must be JSON strings");
        }
        const std::string key = entry.first.Scalar();
        if (!fields.emplace(key, entry.second).second) {
            failRow(ctx, what.empty() ? key : what + "." + key, "duplicate key");
        }
    }
    return fields;
}

const YAML::Node& requireField(const NodeMap& fields, const RowContext& ctx, const std::string& key) {
    const auto iterator = fields.find(key);
    if (iterator == fields.end()) {
        failRow(ctx, key, "missing required legacy replay field");
    }
    return iterator->second;
}

YAML::Node parseJsonLine(const std::string& line, const RowContext& ctx) {
    try {
        const std::vector<YAML::Node> documents = YAML::LoadAll(line);
        if (documents.size() != 1) {
            failRow(ctx, "", "expected exactly one JSON value per line");
        }
        return documents.front();
    } catch (const YAML::Exception& exception) {
        failRow(ctx, "", std::string("invalid JSON: ") + exception.what());
    }
}

RuntimeTime readTimeSeconds(const YAML::Node& node, const RowContext& ctx, const std::string& field) {
    const double seconds = readNumber(node, ctx, field);
    if (std::abs(seconds) > kMaxRepresentableSeconds) {
        failRow(ctx, field, "timestamp seconds value is outside RuntimeTime range");
    }
    const double nanoseconds = seconds * 1.0e9;
    if (!std::isfinite(nanoseconds) ||
        nanoseconds > static_cast<double>(std::numeric_limits<std::int64_t>::max()) ||
        nanoseconds < static_cast<double>(std::numeric_limits<std::int64_t>::min())) {
        failRow(ctx, field, "timestamp overflows int64 nanoseconds");
    }
    return RuntimeTime::fromNanoseconds(static_cast<std::int64_t>(std::llround(nanoseconds)));
}

std::vector<double> readNumberArray(const YAML::Node& node, std::size_t expected, const RowContext& ctx,
                                    const std::string& field) {
    if (!node.IsSequence() || node.size() != expected) {
        failRow(ctx, field, "expected an array of " + std::to_string(expected) + " finite numbers");
    }
    std::vector<double> values;
    values.reserve(expected);
    for (std::size_t index = 0; index < expected; ++index) {
        values.push_back(readNumber(node[index], ctx, field + "[" + std::to_string(index) + "]"));
    }
    return values;
}

/// 旧 px4Telemetry 的输入解释：attitude_wxyz 为 PX4 NED/FRD 姿态，旧机载转成局部 FLU 姿态用的是
/// _FLIP * R * _FLIP（_FLIP = diag(1,-1,-1)）；本转换器保持与旧回放完全相同的矩阵/四元数解释，
/// 不自行引入旧 route 的场地 yaw offset，也不把旧“局部 FLU”姿态冒充已标定的场地 ENU。
/// 范数容差沿用旧实现的 0.01（新格式要求单位四元数，因此这里归一化后再输出）。
Quaternion legacyPx4QuaternionToLegacyLocalFlu(const std::vector<double>& wxyz, const RowContext& ctx) {
    const double norm = std::sqrt(wxyz[0] * wxyz[0] + wxyz[1] * wxyz[1] + wxyz[2] * wxyz[2] + wxyz[3] * wxyz[3]);
    if (!std::isfinite(norm) || std::abs(norm - 1.0) > kLegacyAttitudeNormTolerance) {
        failRow(ctx, "attitude_wxyz", "quaternion norm must be within 0.01 of 1");
    }
    const Quaternion px4(wxyz[0] / norm, wxyz[1] / norm, wxyz[2] / norm, wxyz[3] / norm);
    const Matrix3 rotation = px4.toRotationMatrix();
    Matrix3 flip = Matrix3::Zero();
    flip(0, 0) = 1.0;
    flip(1, 1) = -1.0;
    flip(2, 2) = -1.0;
    Quaternion result(flip * rotation * flip);
    result.normalize();
    return result;
}

void validateLegacyImu(const YAML::Node& node, std::int64_t stampNs, const RowContext& ctx) {
    if (!node.IsSequence()) {
        failRow(ctx, "imu_frd", "expected a 2D array of IMU rows");
    }
    if (node.size() < 4) {
        failRow(ctx, "imu_frd", "expected at least 4 IMU samples");
    }
    const std::size_t count = node.size();
    const std::size_t start = count > kLegacyImuHistoryLimit ? count - kLegacyImuHistoryLimit : 0;
    double previousTime = 0.0;
    bool havePrevious = false;
    for (std::size_t index = start; index < count; ++index) {
        const YAML::Node row = node[index];
        if (!row.IsSequence() || row.size() != 7) {
            failRow(ctx, "imu_frd", "each IMU row must have 7 finite numbers [t, wx, wy, wz, ax, ay, az]");
        }
        const double sampleTime = readNumber(row[0], ctx, "imu_frd[" + std::to_string(index) + "][0]");
        for (std::size_t column = 1; column < 7; ++column) {
            (void)readNumber(row[column], ctx,
                             "imu_frd[" + std::to_string(index) + "][" + std::to_string(column) + "]");
        }
        if (havePrevious) {
            // 旧 px4Telemetry：np.any(diff <= 0) 或 max(diff) > .032 都拒绝。
            if (!(sampleTime > previousTime)) {
                failRow(ctx, "imu_frd", "IMU timestamps must be strictly increasing");
            }
            if (sampleTime - previousTime > kLegacyImuMaxGapS) {
                failRow(ctx, "imu_frd", "IMU timestamp gap exceeds 0.032 s");
            }
        }
        previousTime = sampleTime;
        havePrevious = true;
    }
    // 旧 px4Telemetry：0 <= stamp-raw[-1,0] <= .032。
    const double stampSeconds = static_cast<double>(stampNs) * 1.0e-9;
    const double age = stampSeconds - previousTime;
    if (!(age >= 0.0) || age > kLegacyImuMaxGapS + 1.0e-9) {
        failRow(ctx, "imu_frd", "last IMU sample must be within [stamp-0.032, stamp]");
    }
}

/// 行内可选 tof 对象镜像旧 TofFrame：stamp/encoding/values/valid/no_return。
struct LegacyTofFrame {
    RuntimeTime sampleTime{};
    TmfEncoding encoding{TmfEncoding::SlantMillimeters};
    std::uint8_t zonesPerSide{0};
    std::vector<float> encodedValues;
    std::vector<std::uint8_t> zoneValidMask;
    bool noReturnConfirmed{false};
};

std::uint8_t zonesFromSquareCount(std::size_t rows, const RowContext& ctx, const std::string& field) {
    if (rows != 16 && rows != 32) {
        failRow(ctx, field, "TMF zone grid must be 16x16 or 32x32, got " + std::to_string(rows) + " rows");
    }
    return static_cast<std::uint8_t>(rows);
}

std::vector<float> readLegacyTofValues(const YAML::Node& node, TmfEncoding encoding, std::uint8_t zones,
                                       const RowContext& ctx) {
    if (!node.IsSequence() || node.size() != zones) {
        failRow(ctx, "tof.values", "expected a " + std::to_string(zones) + "x" + std::to_string(zones) +
                                       " array of raw values");
    }
    const bool millimeter = encoding == TmfEncoding::SlantMillimeters || encoding == TmfEncoding::AxialMillimeters;
    const std::size_t zoneCount = static_cast<std::size_t>(zones) * zones;
    std::vector<float> values;
    values.reserve(zoneCount);
    for (std::size_t row = 0; row < zones; ++row) {
        const YAML::Node rowNode = node[row];
        if (!rowNode.IsSequence() || rowNode.size() != zones) {
            failRow(ctx, "tof.values", "expected a " + std::to_string(zones) + "x" + std::to_string(zones) +
                                           " array of raw values");
        }
        for (std::size_t column = 0; column < zones; ++column) {
            const std::string field = "tof.values[" + std::to_string(row) + "][" + std::to_string(column) + "]";
            const YAML::Node valueNode = rowNode[column];
            if (valueNode.IsNull()) {
                if (millimeter) {
                    failRow(ctx, field, "null is not allowed for millimeter encodings; expected raw uint16 code");
                }
                values.push_back(std::numeric_limits<float>::quiet_NaN());
                continue;
            }
            const double value = readNumber(valueNode, ctx, field);
            if (millimeter) {
                if (value < 0.0 || value > 65535.0 || std::floor(value) != value) {
                    failRow(ctx, field, "expected an integer raw code in [0, 65535] for millimeter encoding");
                }
                values.push_back(static_cast<float>(value));
            } else {
                const float floatValue = static_cast<float>(value);
                if (!std::isfinite(floatValue)) {
                    failRow(ctx, field, "axial_m value is outside float range");
                }
                values.push_back(floatValue);
            }
        }
    }
    return values;
}

std::vector<std::uint8_t> readLegacyTofMask(const YAML::Node& node, std::uint8_t zones, const RowContext& ctx) {
    if (!node.IsSequence() || node.size() != zones) {
        failRow(ctx, "tof.valid", "expected a " + std::to_string(zones) + "x" + std::to_string(zones) +
                                      " boolean mask");
    }
    std::vector<std::uint8_t> mask;
    mask.reserve(static_cast<std::size_t>(zones) * zones);
    for (std::size_t row = 0; row < zones; ++row) {
        const YAML::Node rowNode = node[row];
        if (!rowNode.IsSequence() || rowNode.size() != zones) {
            failRow(ctx, "tof.valid", "expected a " + std::to_string(zones) + "x" + std::to_string(zones) +
                                          " boolean mask");
        }
        for (std::size_t column = 0; column < zones; ++column) {
            const bool valid = readBool(rowNode[column], ctx,
                                        "tof.valid[" + std::to_string(row) + "][" + std::to_string(column) + "]");
            mask.push_back(valid ? 1u : 0u);
        }
    }
    return mask;
}

LegacyTofFrame readInlineTof(const NodeMap& rowFields, std::int64_t rowStampNs, const RowContext& ctx) {
    LegacyTofFrame frame;
    const NodeMap tof = readObject(requireField(rowFields, ctx, "tof"), ctx, "tof");
    static const std::set<std::string> kAllowed = {"stamp", "encoding", "values", "valid", "no_return", "noReturn"};
    for (const auto& entry : tof) {
        if (!kAllowed.count(entry.first)) {
            failRow(ctx, "tof." + entry.first, "unknown key in inline tof object");
        }
    }
    if (tof.count("no_return") && tof.count("noReturn")) {
        failRow(ctx, "tof", "specify only one of no_return / noReturn");
    }
    frame.sampleTime = readTimeSeconds(requireField(tof, ctx, "stamp"), ctx, "tof.stamp");
    const std::int64_t tofStampNs = frame.sampleTime.nanoseconds();
    if (tofStampNs > rowStampNs || rowStampNs - tofStampNs > kLegacyMaxTofAgeNs) {
        failRow(ctx, "tof.stamp", "TMF sample time must be within [row stamp - 0.200 s, row stamp]");
    }
    std::string encodingText = "slant_mm";
    if (tof.count("encoding")) {
        encodingText = readString(tof.at("encoding"), ctx, "tof.encoding");
    }
    if (encodingText == "slant_mm") {
        frame.encoding = TmfEncoding::SlantMillimeters;
    } else if (encodingText == "axial_mm") {
        frame.encoding = TmfEncoding::AxialMillimeters;
    } else if (encodingText == "axial_m") {
        frame.encoding = TmfEncoding::AxialMeters;
    } else {
        failRow(ctx, "tof.encoding", "unknown TMF encoding '" + encodingText +
                                         "' (expected slant_mm, axial_mm or axial_m)");
    }
    const YAML::Node valuesNode = requireField(tof, ctx, "values");
    if (!valuesNode.IsSequence()) {
        failRow(ctx, "tof.values", "expected a 16x16 or 32x32 array");
    }
    frame.zonesPerSide = zonesFromSquareCount(valuesNode.size(), ctx, "tof.values");
    frame.encodedValues = readLegacyTofValues(valuesNode, frame.encoding, frame.zonesPerSide, ctx);
    if (tof.count("valid")) {
        frame.zoneValidMask = readLegacyTofMask(tof.at("valid"), frame.zonesPerSide, ctx);
    }
    if (tof.count("no_return")) {
        frame.noReturnConfirmed = readBool(tof.at("no_return"), ctx, "tof.no_return");
    } else if (tof.count("noReturn")) {
        frame.noReturnConfirmed = readBool(tof.at("noReturn"), ctx, "tof.noReturn");
    }
    return frame;
}

// -----------------------------------------------------------------------------
// 旧 images npz 只读最小解析器：仅支持 ZIP_STORED 的 .npy（np.savez 默认格式），读取 tof 数组。
// 旧回放代码只读取 images['front'/'tag'/'tof']；front/tag 无法进入 bb.replay.v1，跳过并计数。
// 不支持压缩 zip/npz、ZIP64、data descriptor；遇到即明确报错（不静默丢 TMF）。
// -----------------------------------------------------------------------------

std::uint16_t littleEndian16(const unsigned char* bytes) {
    return static_cast<std::uint16_t>(bytes[0]) |
           static_cast<std::uint16_t>(static_cast<std::uint16_t>(bytes[1]) << 8);
}

std::uint32_t littleEndian32(const unsigned char* bytes) {
    return static_cast<std::uint32_t>(bytes[0]) |
           (static_cast<std::uint32_t>(bytes[1]) << 8) |
           (static_cast<std::uint32_t>(bytes[2]) << 16) |
           (static_cast<std::uint32_t>(bytes[3]) << 24);
}

bool readFileBytes(const Path& path, std::vector<unsigned char>& bytes, std::string& error) {
    std::error_code sizeError;
    const auto size = std::filesystem::file_size(path, sizeError);
    if (sizeError) {
        error = "cannot stat file: " + sizeError.message();
        return false;
    }
    if (size > kMaxImagesBytes) {
        error = "images file is too large (limit " + std::to_string(kMaxImagesBytes) + " bytes)";
        return false;
    }
    std::ifstream input(path, std::ios::binary);
    if (!input.is_open()) {
        error = "cannot open file";
        return false;
    }
    bytes.resize(static_cast<std::size_t>(size));
    if (size > 0) {
        input.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(size));
        if (!input) {
            error = "failed while reading file";
            return false;
        }
    }
    return true;
}

struct ZipEntryInfo {
    std::string name;
    std::vector<unsigned char> data;
};

bool readStoredZipEntries(const std::vector<unsigned char>& bytes, std::vector<std::string>& names,
                          std::optional<ZipEntryInfo>& tofEntry, std::string& error) {
    // 通过 EOCD 中央目录读取：np.savez 可能写 data descriptor，本地头里的尺寸为 0；中央目录的
    // 尺寸/偏移才是权威值。仅支持 ZIP_STORED entry；tof.npy 若被压缩或为 ZIP64 则明确拒绝。
    if (bytes.size() < 22) {
        error = "not a ZIP archive (too small)";
        return false;
    }
    std::size_t eocd = std::string::npos;
    for (std::size_t position = bytes.size() - 22;; --position) {
        if (position + 4 <= bytes.size() && littleEndian32(bytes.data() + position) == 0x06054b50u) {
            eocd = position;
            break;
        }
        if (position == 0) {
            break;
        }
    }
    if (eocd == std::string::npos) {
        error = "not a ZIP archive (end of central directory not found)";
        return false;
    }
    const std::uint16_t entries = littleEndian16(bytes.data() + eocd + 10);
    const std::uint32_t centralSize = littleEndian32(bytes.data() + eocd + 12);
    const std::uint32_t centralOffset = littleEndian32(bytes.data() + eocd + 16);
    if (entries == 0xFFFFu || centralSize == 0xFFFFFFFFu || centralOffset == 0xFFFFFFFFu) {
        error = "ZIP64 is not supported by legacy images reader";
        return false;
    }
    if (centralOffset > bytes.size() || centralSize > bytes.size() - centralOffset) {
        error = "truncated ZIP central directory";
        return false;
    }
    std::size_t offset = centralOffset;
    for (std::uint16_t index = 0; index < entries; ++index) {
        if (offset + 46 > bytes.size() || littleEndian32(bytes.data() + offset) != 0x02014b50u) {
            error = "invalid ZIP central directory entry";
            return false;
        }
        const std::uint16_t flags = littleEndian16(bytes.data() + offset + 8);
        const std::uint16_t method = littleEndian16(bytes.data() + offset + 10);
        const std::uint32_t compressedSize = littleEndian32(bytes.data() + offset + 20);
        const std::uint32_t uncompressedSize = littleEndian32(bytes.data() + offset + 24);
        const std::uint16_t nameLength = littleEndian16(bytes.data() + offset + 28);
        const std::uint16_t extraLength = littleEndian16(bytes.data() + offset + 30);
        const std::uint16_t commentLength = littleEndian16(bytes.data() + offset + 32);
        const std::uint32_t localOffset = littleEndian32(bytes.data() + offset + 42);
        if (offset + 46 + nameLength + extraLength + commentLength > bytes.size()) {
            error = "truncated ZIP central directory entry";
            return false;
        }
        const std::string name(reinterpret_cast<const char*>(bytes.data() + offset + 46), nameLength);
        names.push_back(name);
        if (name == "tof.npy") {
            if (compressedSize == 0xFFFFFFFFu || uncompressedSize == 0xFFFFFFFFu || localOffset == 0xFFFFFFFFu) {
                error = "ZIP64 tof.npy is not supported";
                return false;
            }
            if (method != 0) {
                error = "compressed tof.npy is not supported (only ZIP_STORED / np.savez is supported)";
                return false;
            }
            if (compressedSize != uncompressedSize) {
                error = "stored tof.npy has inconsistent sizes";
                return false;
            }
            if (static_cast<std::size_t>(localOffset) + 30 > bytes.size() ||
                littleEndian32(bytes.data() + localOffset) != 0x04034b50u) {
                error = "invalid ZIP local header for tof.npy";
                return false;
            }
            const std::uint16_t localNameLength = littleEndian16(bytes.data() + localOffset + 26);
            const std::uint16_t localExtraLength = littleEndian16(bytes.data() + localOffset + 28);
            const std::size_t dataOffset =
                static_cast<std::size_t>(localOffset) + 30 + localNameLength + localExtraLength;
            if (dataOffset > bytes.size() || compressedSize > bytes.size() - dataOffset) {
                error = "truncated tof.npy data";
                return false;
            }
            (void)flags;
            tofEntry = ZipEntryInfo{
                name,
                std::vector<unsigned char>(bytes.begin() + static_cast<std::ptrdiff_t>(dataOffset),
                                           bytes.begin() + static_cast<std::ptrdiff_t>(dataOffset + compressedSize))};
        }
        offset += 46 + nameLength + extraLength + commentLength;
    }
    return true;
}

struct NpyU16Array {
    std::uint8_t zones{0};
    std::vector<std::uint16_t> values;
};

bool extractQuotedHeaderValue(const std::string& header, const std::string& key, std::string& value) {
    const std::size_t keyPos = header.find(key);
    if (keyPos == std::string::npos) {
        return false;
    }
    const std::size_t colon = header.find(':', keyPos + key.size());
    if (colon == std::string::npos) {
        return false;
    }
    const std::size_t open = header.find('\'', colon);
    if (open == std::string::npos) {
        return false;
    }
    const std::size_t close = header.find('\'', open + 1);
    if (close == std::string::npos) {
        return false;
    }
    value = header.substr(open + 1, close - open - 1);
    return true;
}

bool parseNpyShape(const std::string& header, std::vector<std::size_t>& shape, std::string& error) {
    const std::size_t shapeKey = header.find("'shape'");
    if (shapeKey == std::string::npos) {
        error = "NPY header missing shape";
        return false;
    }
    const std::size_t open = header.find('(', shapeKey);
    const std::size_t close = open == std::string::npos ? std::string::npos : header.find(')', open);
    if (open == std::string::npos || close == std::string::npos) {
        error = "NPY header has malformed shape";
        return false;
    }
    const std::string inside = header.substr(open + 1, close - open - 1);
    std::size_t start = 0;
    while (start < inside.size()) {
        const std::size_t comma = inside.find(',', start);
        const std::string token = inside.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
        bool hasDigit = false;
        std::size_t value = 0;
        for (const char character : token) {
            if (character >= '0' && character <= '9') {
                hasDigit = true;
                value = value * 10 + static_cast<std::size_t>(character - '0');
            } else if (character != ' ') {
                error = "NPY shape token is not an unsigned integer";
                return false;
            }
        }
        if (hasDigit) {
            shape.push_back(value);
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1;
    }
    return true;
}

bool parseNpyU16(const std::vector<unsigned char>& bytes, NpyU16Array& array, std::string& error) {
    static constexpr std::array<unsigned char, 6> kMagic = {0x93u, 'N', 'U', 'M', 'P', 'Y'};
    if (bytes.size() < 10 || !std::equal(kMagic.begin(), kMagic.end(), bytes.begin())) {
        error = "not a valid .npy file (magic mismatch)";
        return false;
    }
    const std::size_t major = bytes[6];
    std::size_t headerLength = 0;
    std::size_t headerStart = 0;
    if (major == 1) {
        headerLength = littleEndian16(bytes.data() + 8);
        headerStart = 10;
    } else if (major == 2 || major == 3) {
        if (bytes.size() < 12) {
            error = "truncated .npy header";
            return false;
        }
        headerLength = littleEndian32(bytes.data() + 8);
        headerStart = 12;
    } else {
        error = "unsupported .npy version";
        return false;
    }
    if (headerStart + headerLength > bytes.size()) {
        error = "truncated .npy header string";
        return false;
    }
    const std::string header(reinterpret_cast<const char*>(bytes.data() + headerStart), headerLength);
    std::string descr;
    if (!extractQuotedHeaderValue(header, "'descr'", descr)) {
        error = "NPY header missing descr";
        return false;
    }
    std::size_t fortranKey = header.find("'fortran_order'");
    bool fortranOrder = false;
    if (fortranKey != std::string::npos) {
        const std::size_t colon = header.find(':', fortranKey);
        if (colon == std::string::npos) {
            error = "NPY header has malformed fortran_order";
            return false;
        }
        const std::string rest = header.substr(colon + 1);
        if (rest.find("True") != std::string::npos) {
            fortranOrder = true;
        } else if (rest.find("False") == std::string::npos) {
            error = "NPY header has malformed fortran_order";
            return false;
        }
    }
    std::vector<std::size_t> shape;
    if (!parseNpyShape(header, shape, error)) {
        return false;
    }
    std::size_t zones = 0;
    if (shape.size() == 2) {
        if (shape[0] != shape[1] || (shape[0] != 16 && shape[0] != 32)) {
            error = "tof array shape must be 16x16 or 32x32";
            return false;
        }
        zones = shape[0];
    } else if (shape.size() == 1) {
        if (shape[0] == 256) {
            zones = 16;
        } else if (shape[0] == 1024) {
            zones = 32;
        } else {
            error = "flat tof array must have 256 or 1024 elements";
            return false;
        }
    } else {
        error = "tof array must be 2D (16x16/32x32) or flat 256/1024";
        return false;
    }
    const std::size_t elementCount = zones * zones;
    bool littleEndian = true;
    std::size_t elementBytes = 0;
    if (descr == "|u1" || descr == "<u1" || descr == ">u1") {
        elementBytes = 1;
    } else if (descr == "<u2" || descr == "|u2") {
        elementBytes = 2;
    } else if (descr == ">u2") {
        elementBytes = 2;
        littleEndian = false;
    } else {
        error = "unsupported tof dtype '" + descr + "' (expected uint8/uint16 raw codes, e.g. <u2)";
        return false;
    }
    const std::size_t dataOffset = headerStart + headerLength;
    const std::size_t needed = elementCount * elementBytes;
    if (needed > bytes.size() - dataOffset) {
        error = "truncated tof array data";
        return false;
    }
    std::vector<std::uint16_t> values(elementCount);
    for (std::size_t index = 0; index < elementCount; ++index) {
        const unsigned char* element = bytes.data() + dataOffset + index * elementBytes;
        if (elementBytes == 1) {
            values[index] = static_cast<std::uint16_t>(element[0]);
        } else if (littleEndian) {
            values[index] = littleEndian16(element);
        } else {
            values[index] = static_cast<std::uint16_t>((static_cast<std::uint16_t>(element[0]) << 8) | element[1]);
        }
    }
    if (fortranOrder) {
        std::vector<std::uint16_t> transposed(elementCount);
        for (std::size_t row = 0; row < zones; ++row) {
            for (std::size_t column = 0; column < zones; ++column) {
                transposed[row * zones + column] = values[column * zones + row];
            }
        }
        values.swap(transposed);
    }
    array.zones = static_cast<std::uint8_t>(zones);
    array.values.swap(values);
    return true;
}

}  // namespace

namespace {

constexpr const char* kReplaySchema = "bb.replay.v1";

bool isBlankLine(const std::string& line) {
    for (const char character : line) {
        if (character != ' ' && character != static_cast<char>(0x09) && character != static_cast<char>(0x0D) &&
            character != static_cast<char>(0x0A)) {
            return false;
        }
    }
    return true;
}

/// 旧行已知字段集合：旧 replayFrames/_accept 读取的字段 + 转换器扩展 epoch/tof。
/// 其余字段按“真值字段”或“未知字段”分类；两者都不进入输出，只进报告。
const std::set<std::string>& knownLegacyFields() {
    static const std::set<std::string> kKnown = {
        "stamp",       "attitude_wxyz", "imu_frd",    "armed",  "offboard",    "landed",
        "flow_frd",    "gyro_frd",      "dt",         "quality", "distance",   "images",
        "front_stamp", "tof_stamp",     "epoch",      "tof"};
    return kKnown;
}

/// 旧数据中可能出现真值列名（track.csv/调试日志）；它们不得进入正式回放输入。
const std::set<std::string>& truthFieldNames() {
    static const std::set<std::string> kTruthFields = {
        "truth", "truth_state", "truth_pose", "truth_velocity", "truth_time",
        "tx", "ty", "tz", "tvx", "tvy", "tvz", "tyaw", "tpitch", "troll",
        "t_truth", "truth_x", "truth_y", "truth_z", "truth_yaw"};
    return kTruthFields;
}

TmfRawFrame buildTmfFrame(const LegacyTofFrame& legacy, std::int64_t rowStampNs, std::uint64_t rowEpoch,
                          std::uint64_t sequence, const std::string& calibrationVersion) {
    TmfRawFrame frame;
    frame.header.sampleTime = legacy.sampleTime;
    frame.header.receiveTime = RuntimeTime::fromNanoseconds(rowStampNs);
    frame.header.publishTime = RuntimeTime::fromNanoseconds(rowStampNs);
    frame.header.sequence = sequence;
    frame.header.sourceId = 0;
    frame.header.epoch = rowEpoch;
    frame.header.sessionId = 0;
    frame.header.valid = true;
    frame.zonesPerSide = legacy.zonesPerSide;
    frame.encoding = legacy.encoding;
    frame.sourceKind = TmfSourceKind::Replay;
    frame.encodedValues = legacy.encodedValues;
    frame.zoneValidMask = legacy.zoneValidMask;
    frame.noReturnConfirmed = legacy.noReturnConfirmed;
    frame.calibrationVersion = calibrationVersion;
    return frame;
}

struct ImagesTofResult {
    std::optional<LegacyTofFrame> tof;
    std::size_t ignoredArrays{0};
};

/// 读取旧行可选的 images npz。旧 replayFrames 只从 images 取 front/tag/tof，其中仅 tof 可进入
/// bb.replay.v1（front/tag 图像没有对应 payload）；旧 TofFrame 默认 encoding=slant_mm、无有效掩码、
/// noReturn=false，这里逐字保持这些默认值，不推断 noReturn。
ImagesTofResult readImagesNpz(const NodeMap& fields, const Path& baseDirectory, std::int64_t rowStampNs,
                              const RowContext& ctx) {
    const std::string imagesText = readString(requireField(fields, ctx, "images"), ctx, "images");
    if (imagesText.empty()) {
        failRow(ctx, "images", "images path must not be empty");
    }
    Path imagesPath(imagesText);
    if (imagesPath.is_relative()) {
        imagesPath = baseDirectory / imagesPath;
    }
    std::vector<unsigned char> bytes;
    std::string error;
    if (!readFileBytes(imagesPath, bytes, error)) {
        failRow(ctx, "images", "cannot read images file '" + imagesPath.string() + "': " + error);
    }
    std::vector<std::string> names;
    std::optional<ZipEntryInfo> tofEntry;
    if (!readStoredZipEntries(bytes, names, tofEntry, error)) {
        failRow(ctx, "images", "invalid images npz '" + imagesPath.string() + "': " + error);
    }
    ImagesTofResult result;
    for (const std::string& name : names) {
        if (name != "tof.npy") {
            ++result.ignoredArrays;
        }
    }
    if (!tofEntry.has_value()) {
        return result;
    }
    const RuntimeTime tofSample = readTimeSeconds(requireField(fields, ctx, "tof_stamp"), ctx, "tof_stamp");
    const std::int64_t tofStampNs = tofSample.nanoseconds();
    if (tofStampNs > rowStampNs || rowStampNs - tofStampNs > kLegacyMaxTofAgeNs) {
        failRow(ctx, "tof_stamp", "TMF sample time must be within [row stamp - 0.200 s, row stamp]");
    }
    NpyU16Array array;
    if (!parseNpyU16(tofEntry->data, array, error)) {
        failRow(ctx, "images", "invalid tof.npy in '" + imagesPath.string() + "': " + error);
    }
    LegacyTofFrame legacy;
    legacy.sampleTime = tofSample;
    legacy.encoding = TmfEncoding::SlantMillimeters;
    legacy.zonesPerSide = array.zones;
    legacy.encodedValues.reserve(array.values.size());
    for (const std::uint16_t value : array.values) {
        legacy.encodedValues.push_back(static_cast<float>(value));
    }
    legacy.noReturnConfirmed = false;
    result.tof = std::move(legacy);
    return result;
}

}  // namespace

ReplayMetadata defaultLegacyReplayMetadata(const ReplayMetadata& overrides) {
    ReplayMetadata metadata = overrides;
    if (metadata.schema.empty()) {
        metadata.schema = kReplaySchema;
    }
    const auto fill = [](std::string& field, const char* fallback) {
        if (field.empty()) {
            field = fallback;
        }
    };
    fill(metadata.recordedAtWall, "unknown");
    fill(metadata.platform, "unknown");
    fill(metadata.applicationMode, "replay");
    fill(metadata.gitBaseline, "unknown");
    fill(metadata.gitDirty, "unknown");
    fill(metadata.submoduleStatus, "unknown");
    fill(metadata.buildType, "unknown");
    fill(metadata.calibrationVersion, "unknown");
    fill(metadata.missionName, "unknown");
    fill(metadata.scenario, "legacy_replay");
    fill(metadata.timeSource, "legacy_replay_seconds");
    fill(metadata.inputSource, "legacy_frames_jsonl");
    return metadata;
}

OldReplayConversionResult convertOldReplayStream(std::istream& input, const std::filesystem::path& sourceName,
                                                  const std::filesystem::path& baseDirectory,
                                                  const OldReplayConversionOptions& options) {
    if (options.defaultEpoch < 1) {
        throw std::invalid_argument("OldReplayConverter: defaultEpoch must be >= 1");
    }
    if (options.metadata.schema != kReplaySchema) {
        throw OldReplayConversionError("legacy replay options error: unsupported metadata schema '" +
                                       options.metadata.schema + "' (expected '" + std::string(kReplaySchema) + "')");
    }
    const ReplayMetadata metadata = defaultLegacyReplayMetadata(options.metadata);

    OldReplayConversionResult result;
    result.file.metadata = metadata;
    OldReplayConversionReport& report = result.report;
    const std::string source = sourceName.string();
    std::set<std::string> truthFields;
    std::set<std::string> unknownFields;

    std::uint64_t telemetrySequence = 0;
    std::uint64_t tmfSequence = 0;
    bool haveRow = false;
    std::uint64_t previousEpoch = 0;
    std::int64_t previousStampNs = 0;
    std::string line;
    std::size_t lineNumber = 0;

    while (std::getline(input, line)) {
        ++lineNumber;
        if (!line.empty() && line.back() == static_cast<char>(0x0D)) {
            line.pop_back();
        }
        if (lineNumber == 1 && line.size() >= 3 && static_cast<unsigned char>(line[0]) == 0xEF &&
            static_cast<unsigned char>(line[1]) == 0xBB && static_cast<unsigned char>(line[2]) == 0xBF) {
            line.erase(0, 3);
        }
        if (isBlankLine(line)) {
            continue;
        }
        const RowContext ctx{source, lineNumber};
        const YAML::Node root = parseJsonLine(line, ctx);
        const NodeMap fields = readObject(root, ctx, "");

        for (const auto& entry : fields) {
            if (knownLegacyFields().count(entry.first) != 0) {
                continue;
            }
            if (truthFieldNames().count(entry.first) != 0) {
                truthFields.insert(entry.first);
                ++report.droppedTruthFieldValues;
            } else {
                unknownFields.insert(entry.first);
                ++report.unknownFieldValues;
            }
        }

        std::uint64_t rowEpoch = options.defaultEpoch;
        if (fields.count("epoch") != 0) {
            rowEpoch = readUint64(fields.at("epoch"), ctx, "epoch");
            if (rowEpoch < 1) {
                failRow(ctx, "epoch", "epoch must be >= 1");
            }
        }
        const RuntimeTime sampleTime = readTimeSeconds(requireField(fields, ctx, "stamp"), ctx, "stamp");
        const std::int64_t sampleNs = sampleTime.nanoseconds();
        if (haveRow) {
            if (rowEpoch < previousEpoch) {
                failRow(ctx, "epoch", "epoch must be non-decreasing within legacy replay (got " +
                                          std::to_string(rowEpoch) + " after " + std::to_string(previousEpoch) + ")");
            }
            if (rowEpoch == previousEpoch) {
                // 旧 FlightSession.checkStamp：同代际内 t <= previous -> clock_reset；间隔 > .15 s -> stdout。
                if (sampleNs <= previousStampNs) {
                    failRow(ctx, "stamp", "stamp must be strictly increasing within epoch " +
                                              std::to_string(rowEpoch) + " (got " + std::to_string(sampleNs) +
                                              " ns <= previous " + std::to_string(previousStampNs) + " ns)");
                }
                if (sampleNs - previousStampNs > kLegacyMaxSensorGapNs) {
                    failRow(ctx, "stamp", "telemetry stall: stamp gap " +
                                              std::to_string(sampleNs - previousStampNs) +
                                              " ns exceeds 150 ms within epoch " + std::to_string(rowEpoch));
                }
            }
        }
        previousEpoch = rowEpoch;
        previousStampNs = sampleNs;
        haveRow = true;

        const std::vector<double> attitude =
            readNumberArray(requireField(fields, ctx, "attitude_wxyz"), 4, ctx, "attitude_wxyz");
        const Quaternion attitudeQuaternion = legacyPx4QuaternionToLegacyLocalFlu(attitude, ctx);
        const bool armed = readBool(requireField(fields, ctx, "armed"), ctx, "armed");
        const bool offboard = readBool(requireField(fields, ctx, "offboard"), ctx, "offboard");
        bool landedKnown = false;
        bool landed = false;
        if (fields.count("landed") != 0 && !fields.at("landed").IsNull()) {
            landedKnown = true;
            landed = readBool(fields.at("landed"), ctx, "landed");
        }
        validateLegacyImu(requireField(fields, ctx, "imu_frd"), sampleNs, ctx);
        (void)readNumberArray(requireField(fields, ctx, "flow_frd"), 2, ctx, "flow_frd");
        (void)readNumberArray(requireField(fields, ctx, "gyro_frd"), 3, ctx, "gyro_frd");
        const double dt = readNumber(requireField(fields, ctx, "dt"), ctx, "dt");
        if (!(dt >= kLegacyDtMinS && dt <= kLegacyDtMaxS)) {
            failRow(ctx, "dt", "dt must be within [0.005, 0.15] s");
        }
        const double distance = readNumber(requireField(fields, ctx, "distance"), ctx, "distance");
        if (!(distance > 0.0 && distance <= kLegacyDistanceMaxM)) {
            failRow(ctx, "distance", "distance must be within (0, 6] m");
        }
        const std::int64_t quality = readInt64(requireField(fields, ctx, "quality"), ctx, "quality");
        if (quality < 0 || quality > 255) {
            failRow(ctx, "quality", "quality must be an integer in [0, 255]");
        }

        std::optional<TmfRawFrame> tmfFrame;
        if (fields.count("tof") != 0 && fields.count("images") != 0) {
            failRow(ctx, "tof", "row must not contain both inline tof and images");
        }
        if (fields.count("tof") != 0) {
            const LegacyTofFrame legacyTof = readInlineTof(fields, sampleNs, ctx);
            tmfFrame = buildTmfFrame(legacyTof, sampleNs, rowEpoch, ++tmfSequence, metadata.calibrationVersion);
            ++report.tmfEvents;
            report.hasTmf = true;
        } else if (fields.count("images") != 0) {
            ImagesTofResult images = readImagesNpz(fields, baseDirectory, sampleNs, ctx);
            report.ignoredImageArrays += images.ignoredArrays;
            if (images.tof.has_value()) {
                tmfFrame = buildTmfFrame(*images.tof, sampleNs, rowEpoch, ++tmfSequence, metadata.calibrationVersion);
                ++report.tmfEvents;
                report.hasTmf = true;
            }
        }

        // 旧行里的 imu_frd / flow_frd / gyro_frd / dt / distance / quality 已按旧 _accept 规则校验；
        // 新 bb.replay.v1 没有对应的原始 IMU/光流/测距 payload，且本转换器不实现旧导航估计器，
        // 因此不伪造 NavigationState 或 PX4 速度估计。
        VehicleTelemetry telemetry;
        telemetry.header.sampleTime = sampleTime;
        telemetry.header.receiveTime = sampleTime;
        telemetry.header.publishTime = sampleTime;
        telemetry.header.sequence = ++telemetrySequence;
        telemetry.header.sourceId = 0;
        telemetry.header.epoch = rowEpoch;
        telemetry.header.sessionId = 0;
        telemetry.header.valid = true;
        telemetry.attitudeBodyFluToWorldEnu = attitudeQuaternion;
        telemetry.linkConnected = true;
        telemetry.armed = armed;
        telemetry.offboard = offboard;
        telemetry.landedKnown = landedKnown;
        telemetry.landed = landed;
        telemetry.px4VelocityEstimateValid = false;
        telemetry.px4VelocityNedMps = Vec3::Zero();
        telemetry.px4RestartEpoch = 0;
        telemetry.frameResetEpoch = 0;
        result.file.events.push_back(ReplayEvent{sampleTime, ReplayPayload{telemetry}});
        ++report.telemetryEvents;
        if (tmfFrame.has_value()) {
            // TMF 与旧 _accept 相同：在本行 stamp 时刻交付（sampleTime 为旧 TofFrame 的采样时刻）。
            result.file.events.push_back(ReplayEvent{sampleTime, ReplayPayload{*tmfFrame}});
        }
        ++report.rows;
    }
    if (input.bad()) {
        throw OldReplayConversionError("legacy replay error [file=" + source + "]: failed while reading input");
    }
    if (report.rows == 0) {
        throw OldReplayConversionError("legacy replay error [file=" + source + "]: input contains no legacy replay rows");
    }
    report.droppedTruthFields.assign(truthFields.begin(), truthFields.end());
    report.unknownFields.assign(unknownFields.begin(), unknownFields.end());
    // 生成结果按 bb.replay.v1 时间线再校验一次（同 epoch 单调、epoch 非递减）。
    const ReplayEpochAnalysis epochCheck = analyzeReplayEpochs(result.file);
    if (!epochCheck.ok) {
        throw OldReplayConversionError("legacy replay error [file=" + source +
                                       "]: generated replay failed epoch timeline check [key=" + epochCheck.key +
                                       "]: " + epochCheck.message);
    }
    report.epochTransitions = epochCheck.timeline.transitions;
    report.firstEpoch = epochCheck.timeline.firstEpoch;
    report.lastEpoch = epochCheck.timeline.lastEpoch;
    return result;
}

OldReplayConversionResult convertOldReplayFile(const std::filesystem::path& inputPath,
                                               const OldReplayConversionOptions& options) {
    std::error_code existenceError;
    if (!std::filesystem::is_regular_file(inputPath, existenceError)) {
        throw OldReplayConversionError("legacy replay error [file=" + inputPath.string() +
                                       "]: file does not exist or is not a regular file");
    }
    std::ifstream input(inputPath, std::ios::binary);
    if (!input.is_open()) {
        throw OldReplayConversionError("legacy replay error [file=" + inputPath.string() +
                                       "]: cannot open file for reading");
    }
    return convertOldReplayStream(input, inputPath, inputPath.parent_path(), options);
}

}  // namespace boomBirds
