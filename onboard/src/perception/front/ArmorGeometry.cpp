#include "perception/front/ArmorGeometry.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Geometry>

namespace boomBirds::front {

namespace {
constexpr double kPi = 3.14159265358979323846;
const Vec3 kBlueOrigin{1.03237595, 1.03237595, 1.812};
const Matrix3 kBlueBasis = []() {
    Matrix3 basis;
    const double halfSqrt2 = std::sqrt(2.0) * 0.5;
    basis << halfSqrt2, -halfSqrt2, 0.0,
             halfSqrt2, halfSqrt2, 0.0,
             0.0, 0.0, 1.0;
    return basis;
}();
const std::array<Vec2, 4> kOffsets = {
    Vec2{-0.1, 0.09}, Vec2{-0.1, -0.09}, Vec2{0.1, 0.09}, Vec2{0.1, -0.09}};
constexpr double kBoardSizeX = 0.188;
constexpr double kBoardSizeY = 0.166;
constexpr double kBoardDepth = 0.012;
constexpr double kPlateCenterX = 0.100;
constexpr double kPlateCenterY = 0.090;
// 来自旧 assets/rmuc2027_plates.json：四个机位共用同一组板内偏移与尺寸（mm）。
const std::array<ArmorTagSpec, 8> kRelativeTags = {{
    {0, 5.0, 0.0, 44.0},
    {1, -30.0, 0.0, 10.0},
    {2, 0.0, 48.0, 28.0},
    {3, 0.0, -48.0, 28.0},
    {4, -43.0, 54.0, 24.0},
    {5, 43.0, 54.0, 24.0},
    {6, -43.0, -54.0, 24.0},
    {7, 43.0, -54.0, 24.0},
}};
const std::array<Vec3, 4> kCornerSigns = {
    Vec3{-1.0, 1.0, 0.0}, Vec3{1.0, 1.0, 0.0}, Vec3{1.0, -1.0, 0.0}, Vec3{-1.0, -1.0, 0.0}};

const char* teamChinese(Team team) noexcept { return team == Team::Blue ? "蓝" : "红"; }

Vec3 scaledOrigin(Team team) {
    const double sign = team == Team::Blue ? 1.0 : -1.0;
    return Vec3{sign * kBlueOrigin.x(), sign * kBlueOrigin.y(), kBlueOrigin.z()};
}

Matrix3 scaledBasis(Team team) {
    const double sign = team == Team::Blue ? 1.0 : -1.0;
    Matrix3 basis = kBlueBasis;
    basis.col(0) *= sign;
    basis.col(1) *= sign;
    return basis;
}

}  // namespace

Vec3 armorBlueOrigin() { return kBlueOrigin; }
Matrix3 armorBlueBasis() { return kBlueBasis; }
Vec3 armorOrigin(Team team) { return scaledOrigin(team); }
Matrix3 armorBasis(Team team) { return scaledBasis(team); }
std::array<Vec2, 4> armorOffsets() { return kOffsets; }
Vec2 armorBoardSizeM() { return Vec2{kBoardSizeX, kBoardSizeY}; }
double armorBoardDepthM() { return kBoardDepth; }
Vec2 armorHalfExtentM() {
    const Vec2 size = armorBoardSizeM();
    return Vec2{0.1 + size.x() * 0.5, 0.09 + size.y() * 0.5};
}

std::array<int, kArmorTagsPerStation> boardIds(int station) {
    if (station < 1 || station > kArmorStationCount) {
        throw std::invalid_argument("station must be 1..4");
    }
    std::array<int, kArmorTagsPerStation> ids{};
    for (int index = 0; index < kArmorTagsPerStation; ++index) {
        ids[static_cast<std::size_t>(index)] = 100 + 10 * (station - 1) + index;
    }
    return ids;
}

std::vector<ArmorStationLayout> layout(Team team) {
    const Vec3 origin = scaledOrigin(team);
    const Matrix3 basis = scaledBasis(team);
    const double sign = team == Team::Blue ? 1.0 : -1.0;
    std::vector<ArmorStationLayout> result;
    result.reserve(kArmorStationCount);
    for (int station = 1; station <= kArmorStationCount; ++station) {
        const Vec2& offset = kOffsets[static_cast<std::size_t>(station - 1)];
        const Vec3 center = origin + basis.leftCols<2>() * offset;
        const bool odd = (station % 2) == 1;
        const double yawDeg = (odd == (sign > 0.0)) ? 135.0 : -45.0;
        result.push_back(ArmorStationLayout{station, center, yawDeg * kPi / 180.0});
    }
    return result;
}

std::vector<ArmorTagSpec> tagsForStation(int station) {
    (void)boardIds(station);
    std::vector<ArmorTagSpec> tags;
    tags.reserve(kArmorTagsPerStation);
    const int baseId = 100 + 10 * (station - 1);
    for (const ArmorTagSpec& relative : kRelativeTags) {
        tags.push_back(ArmorTagSpec{baseId + relative.id, relative.xMm, relative.yMm, relative.sizeMm});
    }
    return tags;
}

std::optional<ArmorTagSpec> tagSpec(int tagId) {
    if (tagId < 100 || tagId > 137) {
        return std::nullopt;
    }
    const int stationIndex = (tagId - 100) / 10;
    const int relativeIndex = (tagId - 100) % 10;
    if (stationIndex < 0 || stationIndex >= kArmorStationCount || relativeIndex >= kArmorTagsPerStation) {
        return std::nullopt;
    }
    const ArmorTagSpec& relative = kRelativeTags[static_cast<std::size_t>(relativeIndex)];
    return ArmorTagSpec{100 + 10 * stationIndex + relativeIndex, relative.xMm, relative.yMm, relative.sizeMm};
}

std::array<Vec3, 4> tagCorners(const ArmorTagSpec& tag) {
    std::array<Vec3, 4> corners{};
    for (std::size_t index = 0; index < corners.size(); ++index) {
        corners[index] = Vec3{tag.xMm * 0.001, tag.yMm * 0.001, 0.0} +
                         kCornerSigns[index] * (tag.sizeMm * 0.001 * 0.5);
    }
    return corners;
}

std::array<Vec3, 4> surfaceCorners(Team team) {
    const Vec3 origin = scaledOrigin(team);
    const Matrix3 basis = scaledBasis(team);
    const Vec2 half = armorHalfExtentM();
    std::array<Vec3, 4> corners{};
    for (std::size_t index = 0; index < corners.size(); ++index) {
        const Vec3 local{kCornerSigns[index].x() * half.x(), kCornerSigns[index].y() * half.y(), 0.0};
        corners[index] = origin + basis * local;
    }
    return corners;
}

std::array<Vec3, 4> worldTagCorners(Team team, int station, int tagId) {
    const auto stationIds = boardIds(station);
    if (std::find(stationIds.begin(), stationIds.end(), tagId) == stationIds.end()) {
        throw std::invalid_argument("tag id does not belong to station");
    }
    const std::optional<ArmorTagSpec> spec = tagSpec(tagId);
    if (!spec.has_value()) {
        throw std::invalid_argument("unknown armor tag id");
    }
    const auto layouts = layout(team);
    const Vec3 center = layouts[static_cast<std::size_t>(station - 1)].centerM;
    const Matrix3 basis = scaledBasis(team);
    const auto local = tagCorners(*spec);
    std::array<Vec3, 4> result{};
    for (std::size_t index = 0; index < result.size(); ++index) {
        result[index] = center + basis * local[index];
    }
    return result;
}

bool coversBoard(const Vec3& boardLocalPoint) {
    const double ax = std::abs(boardLocalPoint.x());
    const double ay = std::abs(boardLocalPoint.y());
    return std::abs(ax - kPlateCenterX) <= kBoardSizeX * 0.5 &&
           std::abs(ay - kPlateCenterY) <= kBoardSizeY * 0.5;
}

const char* toString(ArmorKind kind) noexcept {
    return kind == ArmorKind::Base ? "base" : "outpost";
}

ArmorKind armorKindFromString(std::string_view text) {
    if (text == "base") {
        return ArmorKind::Base;
    }
    if (text == "outpost") {
        return ArmorKind::Outpost;
    }
    throw std::invalid_argument("unknown armor kind '" + std::string(text) + "'");
}

double armorHeightM(ArmorKind kind) {
    return kind == ArmorKind::Base ? 0.125 : 0.123;
}

std::string armorLabel(ArmorKind kind, Team side) {
    return std::string(teamChinese(side)) + (kind == ArmorKind::Base ? "方基地中央板 · 1 号板" : "方前哨装甲板");
}

std::vector<ArmorPlate> armorPlates(ArmorKind kind, Team side, double outpostPhaseRad) {
    if (kind == ArmorKind::Base) {
        const double sign = side == Team::Blue ? 1.0 : -1.0;
        const double angle = 27.5 * kPi / 180.0;
        const Vec3 normal{-sign * std::sin(angle), 0.0, std::cos(angle)};
        const Vec3 across{0.0, sign, 0.0};
        const Vec3 center = side == Team::Blue ? Vec3{11.45864, 0.0, 1.07081}
                                                : Vec3{-11.46024, 0.00005, 1.07081};
        Matrix3 axes;
        axes.col(0) = normal;
        axes.col(1) = across;
        axes.col(2) = normal.cross(across);
        return {ArmorPlate{armorLabel(kind, side), center, axes, normal, Vec3{0.00735, 0.0705, 0.0625}}};
    }
    if (!std::isfinite(outpostPhaseRad)) {
        throw std::invalid_argument("outpost phase must be finite");
    }
    const double slope = kPi / 120.0;
    const double tilt = kPi / 12.0;
    const std::array<double, 3> levels = {-0.132, 0.072, -0.030};
    const double numeric = side == Team::Blue ? 1.0 : -1.0;
    const Vec3 up{0.0, numeric * std::sin(slope), std::cos(slope)};
    std::vector<ArmorPlate> result;
    result.reserve(3);
    for (std::size_t index = 0; index < levels.size(); ++index) {
        const double angle = outpostPhaseRad + static_cast<double>(index) * 2.0 * kPi / 3.0;
        const double sine = std::sin(angle);
        const double cosine = std::cos(angle);
        const Vec3 radial{numeric * cosine, numeric * sine * std::cos(slope), -sine * std::sin(slope)};
        const Vec3 normal = std::cos(tilt) * radial - std::sin(tilt) * up;
        const Vec3 across = up.cross(radial);
        const Vec3 center = Vec3{numeric * 3.1, numeric * 3.89414, 1.49} + radial * 0.268 + up * levels[index];
        Matrix3 axes;
        axes.col(0) = normal;
        axes.col(1) = across;
        axes.col(2) = normal.cross(across);
        const std::string label = std::string(teamChinese(side)) + "方前哨 · " + std::to_string(index + 1) + " 号板";
        result.push_back(ArmorPlate{label, center, axes, normal, Vec3{0.021, 0.07, 0.0615}});
    }
    return result;
}

std::optional<ArmorFix> localizeArmor(const ArmorDetection& detection, const RigidPose& pose,
                                      const Vec3& leverM, ArmorKind expectedKind, Team expectedSide,
                                      double stamp, const FrontCameraModel& camera) {
    camera.validate();
    if (detection.kind != expectedKind || detection.side != expectedSide) {
        return std::nullopt;
    }
    const double x = detection.xPx;
    const double y = detection.yPx;
    const double width = detection.widthPx;
    const double height = detection.heightPx;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(width) || !std::isfinite(height) ||
        !std::isfinite(detection.score) || !std::isfinite(stamp) || !(width > 0.0) || !(height > 0.0) ||
        !(x >= 0.0) || !(y >= 0.0) || x + width > static_cast<double>(camera.width) ||
        y + height > static_cast<double>(camera.height)) {
        return std::nullopt;
    }
    if (!pose.isFinite() || !leverM.allFinite()) {
        return std::nullopt;
    }
    const double distance = camera.fy * armorHeightM(expectedKind) / height;
    if (!(distance >= 0.25 && distance <= 6.0)) {
        return std::nullopt;
    }
    const Matrix3 rotation = pose.rotation();
    const Vec3 rayRaw{1.0, -(x + 0.5 * width - camera.cx) / camera.fx,
                      -(y + 0.5 * height - camera.cy) / camera.fy};
    Vec3 ray = rotation * rayRaw;
    ray /= std::max(ray.norm(), 1.0e-9);
    const Vec3 cameraPosition = pose.positionM + rotation * leverM;
    const Vec3 center = cameraPosition + ray * distance;
    return ArmorFix{armorLabel(expectedKind, expectedSide), center, distance, detection.score, x, y, width, height, stamp};
}

}  // namespace boomBirds::front
