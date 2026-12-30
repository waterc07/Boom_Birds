#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "common/types/Geometry.hpp"
#include "perception/front/FrontGeometry.hpp"
#include "perception/front/FrontTeam.hpp"

namespace boomBirds::front {

/// 27UC A12 四机位板阵几何（与旧 flight/perception/rmuc2027_plates.py 同源）。
/// 板内坐标：+X 向右、+Y 向机头、+Z 向上；板面 z=0，厚度仅用于场景/碰撞；世界 ENU、米。
/// 本模块只迁移几何/角点，不迁移下视纹理渲染、PNG 资产与仿真场景改写。
struct ArmorStationLayout {
    int station{0};
    Vec3 centerM{Vec3::Zero()};  ///< 板顶中心 ENU
    double yawRad{0.0};          ///< 机头偏航（旧 layout 返回值）
};

struct ArmorTagSpec {
    int id{0};
    double xMm{0.0};
    double yMm{0.0};
    double sizeMm{0.0};
};

inline constexpr int kArmorStationCount = 4;
inline constexpr int kArmorTagsPerStation = 8;

[[nodiscard]] Vec3 armorBlueOrigin();
[[nodiscard]] Matrix3 armorBlueBasis();
[[nodiscard]] Vec3 armorOrigin(Team team);
[[nodiscard]] Matrix3 armorBasis(Team team);
/// 四块停机板相对板阵中心的偏移（m），顺序 P01..P04：(-.1,+.09),(-.1,-.09),(+.1,+.09),(+.1,-.09)。
[[nodiscard]] std::array<Vec2, 4> armorOffsets();
[[nodiscard]] Vec2 armorBoardSizeM();
[[nodiscard]] double armorBoardDepthM();
[[nodiscard]] Vec2 armorHalfExtentM();

/// P01..P04 -> 八码 ID（100..107、110..117、120..127、130..137）；station 非 1..4 抛 std::invalid_argument。
[[nodiscard]] std::array<int, kArmorTagsPerStation> boardIds(int station);
/// 返回 P01..P04 的编号、板顶中心 ENU 与机头偏航；蓝/红按 ENU 原点镜像。
[[nodiscard]] std::vector<ArmorStationLayout> layout(Team team);
/// 某机位 8 个码的板内几何（相对板阵中心，单位 mm）；数据取自旧 assets/rmuc2027_plates.json。
[[nodiscard]] std::vector<ArmorTagSpec> tagsForStation(int station);
/// 全阵任意合法码（100..137，末位 0..7）；不合法返回 nullopt。
[[nodiscard]] std::optional<ArmorTagSpec> tagSpec(int tagId);
/// 码四角在板内坐标（米，z=0）：左上(-x,+y)、右上(+x,+y)、右下(+x,-y)、左下(-x,-y)。
[[nodiscard]] std::array<Vec3, 4> tagCorners(const ArmorTagSpec& tag);
/// 板阵外轮廓四角（世界 ENU，米）：顺序 (-,+),(+,+),(+,-),(-,-)，z = 板顶高。
[[nodiscard]] std::array<Vec3, 4> surfaceCorners(Team team);
/// 某一码四角世界 ENU 坐标（板内角点经 basis 旋转并加板心）。
[[nodiscard]] std::array<Vec3, 4> worldTagCorners(Team team, int station, int tagId);
/// 板内点是否落在四块板面之一（旧 covers 语义；xy 为板内坐标）。
[[nodiscard]] bool coversBoard(const Vec3& boardLocalPoint);

/// 27UC 基地/前哨装甲板几何（旧 mission/rmuc2027_armor.py 的 plates(kind, side, motion, t) 离线部分）。
/// 基地 1 块、前哨 3 块；前哨相位由调用方给出（旧运行时控制不使用该几何，仅离线几何复核/评分）。
enum class ArmorKind : std::uint8_t { Base = 0, Outpost = 1 };
[[nodiscard]] const char* toString(ArmorKind kind) noexcept;
[[nodiscard]] ArmorKind armorKindFromString(std::string_view text);
[[nodiscard]] double armorHeightM(ArmorKind kind);
[[nodiscard]] std::string armorLabel(ArmorKind kind, Team side);

struct ArmorPlate {
    std::string label;
    Vec3 centerM{Vec3::Zero()};
    Matrix3 axes{Matrix3::Identity()};  ///< 列：normal, across, cross(normal, across)
    Vec3 normal{Vec3::UnitZ()};
    Vec3 halfM{Vec3::Zero()};
};
[[nodiscard]] std::vector<ArmorPlate> armorPlates(ArmorKind kind, Team side, double outpostPhaseRad = 0.0);

/// 前视外观检测框的粗定位输入（kind/side/box/score）；不包含任何检测推理。
struct ArmorDetection {
    ArmorKind kind{ArmorKind::Base};
    Team side{Team::Blue};
    double xPx{0.0};
    double yPx{0.0};
    double widthPx{0.0};
    double heightPx{0.0};
    double score{0.0};
};

struct ArmorFix {
    std::string label;
    Vec3 centerM{Vec3::Zero()};
    double rangeM{0.0};
    double score{0.0};
    double xPx{0.0};
    double yPx{0.0};
    double widthPx{0.0};
    double heightPx{0.0};
    double stamp{0.0};
};

/// 旧 mission.rmuc2027_armor.localizeArmor 的几何部分：图像框中心 + 曝光姿态 + 固定板高 -> 粗定位。
/// 要求 detection.kind==expectedKind、detection.side==expectedSide；非法/超范围/错阵营/错类别返回 nullopt。
/// 距离 = fy * armorHeightM(kind) / heightPx；相机杠杆 leverM 在体 FLU 下。相机标定必须显式传入。
[[nodiscard]] std::optional<ArmorFix> localizeArmor(const ArmorDetection& detection, const RigidPose& pose,
                                                   const Vec3& leverM, ArmorKind expectedKind, Team expectedSide,
                                                   double stamp, const FrontCameraModel& camera);

}  // namespace boomBirds::front
