#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <sstream>
#include <thread>
#include <vector>

#include "common/types/Geometry.hpp"
#include "common/types/Status.hpp"
#include "config/ApplicationConfig.hpp"
#include "config/SensorConfig.hpp"
#include "hal/common/RecordingCommandSink.hpp"
#include "hal/interface/ICommandSink.hpp"
#include "hal/simulation/SimulationCommandSink.hpp"
#include "simulation/QuadrotorPlant.hpp"
#include "simulation/SimulationEvaluator.hpp"
#include "simulation/SimulationScenario.hpp"
#include "simulation/SimulationTypes.hpp"
#include "simulation/SimulationWorld.hpp"

namespace boomBirds {
namespace {

RuntimeTime at(double secondsValue) { return RuntimeTime::fromSeconds(secondsValue); }

TruthState makeTruth(double z = 0.0, bool armed = false, bool offboard = false, bool landed = true,
                     double yaw = 0.0) {
    TruthState truth;
    truth.time = at(0.0);
    truth.positionEnuM = Vec3{0.0, 0.0, z};
    truth.velocityEnuMps = Vec3::Zero();
    truth.yawEnuRad = yaw;
    truth.attitudeBodyFluToWorldEnu = rotationFromYaw(yaw);
    truth.armed = armed;
    truth.offboard = offboard;
    truth.landed = landed;
    return truth;
}

VelocityCommand makeCommand(RuntimeTime sampleTime, RuntimeTime validUntil, CommandPurpose purpose,
                            const Vec3& velocity, double yaw = 0.0, std::uint64_t sequence = 1) {
    VelocityCommand command;
    command.header.sampleTime = sampleTime;
    command.header.receiveTime = sampleTime;
    command.header.publishTime = sampleTime;
    command.header.sequence = sequence;
    command.header.valid = true;
    command.validUntil = validUntil;
    command.velocityEnuMps = velocity;
    command.yawEnuRad = yaw;
    command.yawRequired = true;
    command.purpose = purpose;
    return command;
}

VelocityCommand flightAt(RuntimeTime time, const Vec3& velocity, double yaw = 0.0, std::uint64_t sequence = 1,
                         Duration validity = milliseconds(100)) {
    return makeCommand(time, time + validity, CommandPurpose::Flight, velocity, yaw, sequence);
}

VelocityCommand prestreamAt(RuntimeTime time, double yaw = 0.0, std::uint64_t sequence = 1) {
    return makeCommand(time, time + milliseconds(100), CommandPurpose::Prestream, Vec3::Zero(), yaw, sequence);
}

class TempDir {
public:
    TempDir() {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path_ = std::filesystem::temp_directory_path() /
                ("bb_sim_test_" + std::to_string(static_cast<long long>(stamp)));
        std::filesystem::create_directories(path_);
    }
    ~TempDir() {
        std::error_code error;
        std::filesystem::remove_all(path_, error);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

void writeTextFile(const std::filesystem::path& path, const std::string& content) {
    std::ofstream output(path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(output.is_open()) << path;
    output << content;
    output.flush();
    ASSERT_TRUE(output.good()) << path;
}

std::filesystem::path onboardRoot() {
    return BB_ONBOARD_SOURCE_DIR;
}

}  // namespace

// ============================================================================
// SimulationWorld
// ============================================================================

TEST(SimulationWorldTest, TracesSlabBoxesAndGroundWithNearestHit) {
    const std::vector<AxisAlignedBox> boxes{
        AxisAlignedBox{Vec3{5.0, 0.0, 0.0}, Vec3{2.0, 2.0, 2.0}},  // x [4,6], y/z [-1,1]
        AxisAlignedBox{Vec3{9.0, 0.0, 0.0}, Vec3{2.0, 2.0, 2.0}},  // x [8,10]
    };
    const SimulationWorld world(-100.0, boxes);
    const double infinity = std::numeric_limits<double>::infinity();
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3::Zero(), Vec3{1.0, 0.0, 0.0}), 4.0);
    // 非单位方向按单位化后的斜距（米）返回。
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3::Zero(), Vec3{3.0, 0.0, 0.0}), 4.0);
    EXPECT_TRUE(std::isinf(world.traceSlantDistanceM(Vec3::Zero(), Vec3{0.0, 1.0, 0.0})));
    // 起点在盒内（含表面）返回 0。
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3{5.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}), 0.0);
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3{4.0, 0.0, 0.0}, Vec3{-1.0, 0.0, 0.0}), 0.0);
    // 两个盒体取最近命中。
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3{0.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}), 4.0);
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3{7.0, 0.0, 0.0}, Vec3{1.0, 0.0, 0.0}), 1.0);
    // 沿 +y 从侧面命中盒体。
    EXPECT_DOUBLE_EQ(world.traceSlantDistanceM(Vec3{5.0, -2.0, 0.0}, Vec3{0.0, 1.0, 0.0}), 1.0);
    // 射线背向盒体/地面 -> 无交 +inf。
    EXPECT_TRUE(std::isinf(world.traceSlantDistanceM(Vec3{0.0, 0.0, 0.0}, Vec3{-1.0, 0.0, 0.0})));
    EXPECT_EQ(world.traceSlantDistanceM(Vec3::Zero(), Vec3{0.0, 0.0, 0.0}), infinity);
    EXPECT_EQ(world.traceSlantDistanceM(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0},
                                        Vec3{1.0, 0.0, 0.0}),
              infinity);

    const SimulationWorld groundWorld(0.0, {});
    EXPECT_DOUBLE_EQ(groundWorld.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, -1.0}), 1.0);
    EXPECT_TRUE(std::isinf(groundWorld.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, 1.0})));
    EXPECT_TRUE(std::isinf(groundWorld.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0})));
    const Vec3 downForward = Vec3{1.0, 0.0, -0.5}.normalized();
    EXPECT_NEAR(groundWorld.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, downForward), std::sqrt(5.0), 1e-12);
    // 地面比盒体更近时返回地面斜距。
    const SimulationWorld mixed(0.0, {AxisAlignedBox{Vec3{5.0, 0.0, 0.5}, Vec3{2.0, 2.0, 1.0}}});
    const Vec3 towardBoxAndGround = Vec3{1.0, 0.0, -0.5}.normalized();
    EXPECT_NEAR(mixed.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, towardBoxAndGround), std::sqrt(5.0), 1e-12);
    // 水平走向盒体时盒体更近：x=0.5? 5-1=4；水平 z=1.0 在盒内，t=4。
    const SimulationWorld boxWorld(0.0, {AxisAlignedBox{Vec3{5.0, 0.0, 0.5}, Vec3{2.0, 2.0, 1.0}}});
    EXPECT_DOUBLE_EQ(boxWorld.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}), 4.0);
}

TEST(SimulationWorldTest, BoxesOnlyTraceIgnoresGroundPlane) {
    const SimulationWorld boxesOnlyWorld(0.0, {AxisAlignedBox{Vec3{5.0, 0.0, 0.5}, Vec3{2.0, 2.0, 1.0}}});
    // 含地面时朝下射线命中地面；仅盒体时无交 +inf。
    EXPECT_DOUBLE_EQ(boxesOnlyWorld.traceSlantDistanceM(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, -1.0}), 1.0);
    EXPECT_TRUE(std::isinf(boxesOnlyWorld.traceSlantDistanceMBoxesOnly(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, -1.0})));
    // 仅盒体时仍命中盒体。
    EXPECT_DOUBLE_EQ(boxesOnlyWorld.traceSlantDistanceMBoxesOnly(Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0}), 4.0);
    // 空世界仅盒体：地面被忽略，全部 +inf。
    const SimulationWorld emptyWorld(0.0, {});
    EXPECT_TRUE(std::isinf(emptyWorld.traceSlantDistanceMBoxesOnly(Vec3{0.0, 0.0, 1.0}, Vec3{0.0, 0.0, -1.0})));
    EXPECT_TRUE(std::isinf(emptyWorld.traceSlantDistanceMBoxesOnly(Vec3{0.0, 0.0, 1.0}, Vec3{1.0, 0.0, 0.0})));
}
TEST(SimulationWorldTest, RejectsInvalidGroundAndBoxes) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW(SimulationWorld(nan, {}), std::invalid_argument);
    EXPECT_THROW(SimulationWorld(std::numeric_limits<double>::infinity(), {}), std::invalid_argument);
    EXPECT_THROW(SimulationWorld(0.0, {AxisAlignedBox{Vec3::Zero(), Vec3{1.0, 1.0, 0.0}}}), std::invalid_argument);
    EXPECT_THROW(SimulationWorld(0.0, {AxisAlignedBox{Vec3::Zero(), Vec3{1.0, -1.0, 1.0}}}), std::invalid_argument);
    EXPECT_THROW(SimulationWorld(0.0, {AxisAlignedBox{Vec3::Zero(), Vec3{nan, 1.0, 1.0}}}), std::invalid_argument);
    EXPECT_THROW(SimulationWorld(0.0, {AxisAlignedBox{Vec3{nan, 0.0, 0.0}, Vec3{1.0, 1.0, 1.0}}}), std::invalid_argument);
    EXPECT_NO_THROW(SimulationWorld(0.0, {AxisAlignedBox{Vec3{1.0, 2.0, 3.0}, Vec3{0.01, 0.01, 0.01}}}));
}

TEST(SimulationWorldTest, CollidesInflatesBoxesAndChecksGroundOnly) {
    const SimulationWorld world(0.0, {AxisAlignedBox{Vec3{2.0, 0.0, 0.5}, Vec3{0.4, 0.4, 1.0}}});
    EXPECT_TRUE(world.collides(Vec3{2.0, 0.0, 0.5}));
    EXPECT_TRUE(world.collides(Vec3{2.0, 0.0, 0.5}, 0.0));
    // x 下界 1.8，膨胀 0.08 -> 1.72（含边界）。
    EXPECT_TRUE(world.collides(Vec3{1.72, 0.0, 0.5}));
    EXPECT_FALSE(world.collides(Vec3{1.71, 0.0, 0.5}));
    EXPECT_TRUE(world.collides(Vec3{2.0, 0.28, 0.5}));
    EXPECT_FALSE(world.collides(Vec3{2.0, 0.29, 0.5}));
    EXPECT_TRUE(world.collides(Vec3{2.0, 0.0, 1.08}));
    EXPECT_FALSE(world.collides(Vec3{2.0, 0.0, 1.09}));
    EXPECT_FALSE(world.collides(Vec3{2.0, 0.0, 1.081}));
    // 地面：严格低于地面才碰撞；z==ground 与上方任意高度均不碰撞（不设上限）。
    EXPECT_FALSE(world.collides(Vec3{0.0, 0.0, 0.0}));
    EXPECT_FALSE(world.collides(Vec3{0.0, 0.0, 0.0}, 0.08));
    EXPECT_TRUE(world.collides(Vec3{0.0, 0.0, -1.0e-6}));
    EXPECT_FALSE(world.collides(Vec3{0.0, 0.0, 1.0e6}));
    EXPECT_FALSE(world.collides(Vec3{1.79, 0.0, 0.5}, 0.0));
    EXPECT_TRUE(world.collides(Vec3{1.81, 0.0, 0.5}, 0.0));
    EXPECT_TRUE(world.collides(Vec3{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.5}));
    EXPECT_THROW((void)world.collides(Vec3::Zero(), -0.1), std::invalid_argument);
    EXPECT_THROW((void)world.collides(Vec3::Zero(), std::numeric_limits<double>::infinity()), std::invalid_argument);
}

// ============================================================================
// QuadrotorPlant
// ============================================================================

TEST(QuadrotorPlantTest, PrestreamNeedsContinuousStreamForAutoArm) {
    SimulationConfig config;
    config.autoArmPrestream = seconds(2.0);
    config.autoDisarmAfterLanding = seconds(1.0);
    config.maxPlantAccelerationMps2 = 3.0;
    QuadrotorPlant plant(makeTruth(), config);
    std::uint64_t sequence = 1;
    // 1.98 s 连续 prestream + 零速度：不自动解锁。
    for (int i = 0; i <= 99; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(prestreamAt(time, 0.0, sequence++));
    }
    EXPECT_FALSE(plant.truth().armed);
    EXPECT_FALSE(plant.truth().offboard);
    EXPECT_EQ(plant.acceptedCommandCount(), 100u);
    EXPECT_EQ(plant.staleCommandCount(), 0u);
    // 连续到 2.0 s 后自动 armed=true / offboard=true；prestream 命令仍被接受。
    for (int i = 100; i <= 110; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(prestreamAt(time, 0.0, sequence++));
    }
    EXPECT_TRUE(plant.truth().armed);
    EXPECT_TRUE(plant.truth().offboard);
    EXPECT_TRUE(plant.truth().landed);
    EXPECT_EQ(plant.acceptedCommandCount(), 111u);
    EXPECT_NEAR(plant.truth().positionEnuM.z(), 0.0, 1e-12);
}

TEST(QuadrotorPlantTest, PrestreamGapOver200MsResetsAutoArmAccumulation) {
    SimulationConfig config;
    config.autoArmPrestream = seconds(2.0);
    config.autoDisarmAfterLanding = seconds(1.0);
    QuadrotorPlant plant(makeTruth(), config);
    for (int i = 0; i <= 99; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(prestreamAt(time, 0.0, static_cast<std::uint64_t>(i + 1)));
    }
    ASSERT_FALSE(plant.truth().armed);
    // 间隔 320 ms (>200 ms) 后重新累计；此前 1.98 s 作废。
    plant.stepTo(at(2.30));
    plant.applyCommand(prestreamAt(at(2.30), 0.0, 500));
    EXPECT_FALSE(plant.truth().armed);
    for (int i = 1; i <= 99; ++i) {
        const RuntimeTime time = at(2.30 + 0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(prestreamAt(time, 0.0, static_cast<std::uint64_t>(500 + i)));
    }
    EXPECT_FALSE(plant.truth().armed);  // 距重置点 1.98 s
    plant.stepTo(at(4.30));
    plant.applyCommand(prestreamAt(at(4.30), 0.0, 700));
    EXPECT_TRUE(plant.truth().armed);  // 距重置点 2.0 s
    EXPECT_TRUE(plant.truth().offboard);
}

TEST(QuadrotorPlantTest, PrestreamAutoArmCanBeDisabled) {
    SimulationConfig config;
    config.autoArmAfterPrestream = false;
    QuadrotorPlant plant(makeTruth(), config);
    for (int i = 0; i <= 150; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(prestreamAt(time, 0.0, static_cast<std::uint64_t>(i + 1)));
    }
    EXPECT_FALSE(plant.truth().armed);
    EXPECT_FALSE(plant.truth().offboard);
    // 未解锁时 Flight 命令被拒绝。
    plant.stepTo(at(3.02));
    plant.applyCommand(flightAt(at(3.02), Vec3{0.0, 0.0, 0.3}, 0.0, 900));
    EXPECT_EQ(plant.acceptedCommandCount(), 151u);
    EXPECT_FALSE(plant.lastCommandRejectReason().empty());
}

TEST(QuadrotorPlantTest, RejectsInvalidPurposeTimingAndNonFiniteCommands) {
    SimulationConfig config;
    QuadrotorPlant unarmed(makeTruth(), config);
    // 未解锁/offboard 的 Flight：拒绝且不产生命令历史。
    unarmed.applyCommand(flightAt(at(0.0), Vec3{0.0, 0.0, 0.3}));
    EXPECT_EQ(unarmed.acceptedCommandCount(), 0u);
    EXPECT_FALSE(unarmed.lastCommandRejectReason().empty());
    EXPECT_TRUE(unarmed.commandHistory().empty());
    // header.valid=false。
    VelocityCommand invalid = prestreamAt(at(0.0));
    invalid.header.valid = false;
    unarmed.applyCommand(invalid);
    EXPECT_EQ(unarmed.acceptedCommandCount(), 0u);
    EXPECT_FALSE(unarmed.lastCommandRejectReason().empty());
    // prestream 非零速度。
    unarmed.applyCommand(makeCommand(at(0.0), at(0.1), CommandPurpose::Prestream, Vec3{0.1, 0.0, 0.0}));
    EXPECT_EQ(unarmed.acceptedCommandCount(), 0u);
    EXPECT_FALSE(unarmed.lastCommandRejectReason().empty());
    // 未知 purpose 枚举值。
    VelocityCommand unknownPurpose = flightAt(at(0.0), Vec3{0.0, 0.0, 0.0});
    unknownPurpose.purpose = static_cast<CommandPurpose>(7);
    unarmed.applyCommand(unknownPurpose);
    EXPECT_EQ(unarmed.acceptedCommandCount(), 0u);
    EXPECT_FALSE(unarmed.lastCommandRejectReason().empty());

    QuadrotorPlant armed(makeTruth(1.0, true, true, false), config);
    // 未来命令。
    armed.applyCommand(flightAt(at(0.5), Vec3{0.1, 0.0, 0.0}));
    EXPECT_EQ(armed.acceptedCommandCount(), 0u);
    EXPECT_NE(armed.lastCommandRejectReason().find("future"), std::string::npos);
    // 时间窗无效（validUntil <= sampleTime 或 <= now）。
    armed.applyCommand(makeCommand(at(0.0), at(0.0), CommandPurpose::Flight, Vec3{0.1, 0.0, 0.0}));
    EXPECT_EQ(armed.acceptedCommandCount(), 0u);
    EXPECT_FALSE(armed.lastCommandRejectReason().empty());
    // 非有限速度/yaw。
    const double nan = std::numeric_limits<double>::quiet_NaN();
    armed.applyCommand(makeCommand(at(0.0), at(0.1), CommandPurpose::Flight, Vec3{nan, 0.0, 0.0}));
    EXPECT_EQ(armed.acceptedCommandCount(), 0u);
    armed.applyCommand(makeCommand(at(0.0), at(0.1), CommandPurpose::Flight, Vec3{0.1, 0.0, 0.0}, nan));
    EXPECT_EQ(armed.acceptedCommandCount(), 0u);
    // 合法命令后清空最近拒绝原因并记录历史。
    armed.applyCommand(flightAt(at(0.0), Vec3{0.1, 0.0, 0.0}, 0.2, 42));
    EXPECT_EQ(armed.acceptedCommandCount(), 1u);
    EXPECT_TRUE(armed.lastCommandRejectReason().empty());
    ASSERT_EQ(armed.commandHistory().size(), 1u);
    EXPECT_EQ(armed.commandHistory().front().command.header.sequence, 42u);
    EXPECT_DOUBLE_EQ(armed.commandHistory().front().time.seconds(), 0.0);
    // 旧命令有效但样本过旧（>250 ms）：拒绝。
    QuadrotorPlant armedLater(makeTruth(1.0, true, true, false), config);
    armedLater.stepTo(at(0.5));
    armedLater.applyCommand(makeCommand(at(0.1), at(0.7), CommandPurpose::Flight, Vec3{0.1, 0.0, 0.0}));
    EXPECT_EQ(armedLater.acceptedCommandCount(), 0u);
    EXPECT_FALSE(armedLater.lastCommandRejectReason().empty());
}

TEST(QuadrotorPlantTest, LimitsAccelerationAndIntegratesPosition) {
    SimulationConfig config;
    config.maxPlantAccelerationMps2 = 3.0;
    config.autoDisarmAfterLanding = seconds(1.0);
    QuadrotorPlant plant(makeTruth(0.5, true, true, false), config);
    const Vec3 target{0.24, 0.0, 0.18};  // |v| = 0.30 m/s
    Vec3 previousVelocity = Vec3::Zero();
    for (int i = 1; i <= 10; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(flightAt(time, target, 0.0, static_cast<std::uint64_t>(i)));
        const Vec3 velocity = plant.truth().velocityEnuMps;
        EXPECT_LE((velocity - previousVelocity).norm(), 3.0 * 0.02 + 1e-9);
        previousVelocity = velocity;
    }
    // t=0.02 时才收到首条指令，t=0.04..0.12 加速，t=0.12 达到目标并保持到 0.20。
    EXPECT_NEAR(plant.truth().velocityEnuMps.x(), 0.24, 1e-9);
    EXPECT_NEAR(plant.truth().velocityEnuMps.y(), 0.0, 1e-12);
    EXPECT_NEAR(plant.truth().velocityEnuMps.z(), 0.18, 1e-9);
    EXPECT_NEAR(plant.truth().positionEnuM.x(), 0.0336, 1e-6);
    EXPECT_NEAR(plant.truth().positionEnuM.z(), 0.5252, 1e-6);
    EXPECT_FALSE(plant.truth().landed);
}

TEST(QuadrotorPlantTest, TakeoffDescendLandThenAutoDisarm) {
    SimulationConfig config;
    config.maxPlantAccelerationMps2 = 3.0;
    config.autoDisarmAfterLanding = seconds(1.0);
    QuadrotorPlant plant(makeTruth(0.0, true, true, true), config);
    // 起飞：0.3 m/s 爬升 2 s。
    for (int i = 1; i <= 100; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(flightAt(time, Vec3{0.0, 0.0, 0.3}, 0.0, static_cast<std::uint64_t>(i)));
        ASSERT_GE(plant.truth().positionEnuM.z(), 0.0);
    }
    EXPECT_FALSE(plant.truth().landed);
    EXPECT_TRUE(plant.truth().armed);
    EXPECT_TRUE(plant.truth().offboard);
    EXPECT_GT(plant.truth().positionEnuM.z(), 0.5);
    const double cruiseAltitude = plant.truth().positionEnuM.z();
    // 下降：-0.2 m/s，直到落地。
    bool landed = false;
    RuntimeTime landedAt{};
    for (int i = 101; i <= 500; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        ASSERT_GE(plant.truth().positionEnuM.z(), 0.0);
        if (plant.truth().landed) {
            landed = true;
            landedAt = time;
            break;
        }
        plant.applyCommand(flightAt(time, Vec3{0.0, 0.0, -0.2}, 0.0, static_cast<std::uint64_t>(2000 + i)));
    }
    ASSERT_TRUE(landed);
    EXPECT_TRUE(plant.truth().landed);
    EXPECT_DOUBLE_EQ(plant.truth().positionEnuM.z(), 0.0);
    EXPECT_DOUBLE_EQ(plant.truth().velocityEnuMps.norm(), 0.0);
    EXPECT_TRUE(plant.truth().armed);
    EXPECT_TRUE(plant.truth().offboard);
    EXPECT_LT(plant.truth().positionEnuM.z(), cruiseAltitude);
    // 落地后停止发送指令：超过 1 s 自动上锁，但仍保持落地。
    for (int i = 1; i <= 70; ++i) {
        plant.stepTo(landedAt + milliseconds(20 * i));
    }
    EXPECT_FALSE(plant.truth().armed);
    EXPECT_FALSE(plant.truth().offboard);
    EXPECT_TRUE(plant.truth().landed);
    EXPECT_DOUBLE_EQ(plant.truth().positionEnuM.z(), 0.0);
    EXPECT_DOUBLE_EQ(plant.truth().velocityEnuMps.norm(), 0.0);
    // 上锁后 Flight 命令被拒绝。
    plant.applyCommand(flightAt(landedAt + milliseconds(1500), Vec3{0.0, 0.0, 0.3}, 0.0, 9999));
    EXPECT_FALSE(plant.lastCommandRejectReason().empty());
}

TEST(QuadrotorPlantTest, YawTracksTargetAtFiniteRateAndAttitudeIsYawOnly) {
    SimulationConfig config;
    config.autoDisarmAfterLanding = seconds(1.0);
    QuadrotorPlant plant(makeTruth(0.5, true, true, false), config);
    // 前 5 个 tick：t=0.02 采样后于 0.02 收到目标 yaw=1.0；每 20 ms 最多转 1.5*0.02=0.03 rad。
    for (int i = 1; i <= 5; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(flightAt(time, Vec3::Zero(), 1.0, static_cast<std::uint64_t>(i)));
    }
    EXPECT_NEAR(plant.truth().yawEnuRad, 0.12, 1e-9);
    EXPECT_LT(plant.truth().yawEnuRad, 1.0);
    // 继续 0.9 s：足以到达目标 yaw 并保持。
    for (int i = 6; i <= 50; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(flightAt(time, Vec3::Zero(), 1.0, static_cast<std::uint64_t>(i)));
    }
    EXPECT_NEAR(plant.truth().yawEnuRad, 1.0, 1e-9);
    EXPECT_NEAR(yawFromRotation(plant.truth().attitudeBodyFluToWorldEnu), 1.0, 1e-9);
    // 姿态仅为绕 z 的偏航旋转，无倾斜。
    const Matrix3 rotation = plant.truth().attitudeBodyFluToWorldEnu.toRotationMatrix();
    EXPECT_NEAR(rotation(2, 2), 1.0, 1e-12);
    EXPECT_NEAR(rotation(2, 0), 0.0, 1e-12);
    EXPECT_NEAR(rotation(0, 2), 0.0, 1e-12);
}

TEST(QuadrotorPlantTest, ExpiredOrGapCommandBrakesAndCountsStaleOnce) {
    SimulationConfig config;
    config.maxPlantAccelerationMps2 = 3.0;
    config.autoDisarmAfterLanding = seconds(1.0);
    QuadrotorPlant plant(makeTruth(1.0, true, true, false), config);
    // 连续 0.2 s 刷新命令，速度达到 0.3 m/s；最后一条 validUntil=0.30。
    for (int i = 1; i <= 10; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(flightAt(time, Vec3{0.3, 0.0, 0.0}, 0.0, static_cast<std::uint64_t>(i)));
    }
    EXPECT_NEAR(plant.truth().velocityEnuMps.x(), 0.3, 1e-9);
    EXPECT_EQ(plant.staleCommandCount(), 0u);
    // t=0.31 超过 validUntil=0.30：按零目标制动并计 stale 一次。
    plant.stepTo(at(0.31));
    EXPECT_EQ(plant.staleCommandCount(), 1u);
    EXPECT_NEAR(plant.truth().velocityEnuMps.x(), 0.0, 1e-9);
    const double xAtStale = plant.truth().positionEnuM.x();
    plant.stepTo(at(0.40));
    EXPECT_EQ(plant.staleCommandCount(), 1u);
    EXPECT_NEAR(plant.truth().positionEnuM.x(), xAtStale, 1e-12);
    // 时间倒退：拒绝、状态不变并记录原因。
    const TruthState before = plant.truth();
    plant.stepTo(at(0.30));
    EXPECT_EQ(plant.truth().time.nanoseconds(), before.time.nanoseconds());
    EXPECT_DOUBLE_EQ(plant.truth().positionEnuM.x(), before.positionEnuM.x());
    EXPECT_DOUBLE_EQ(plant.truth().velocityEnuMps.x(), before.velocityEnuMps.x());
    EXPECT_EQ(plant.staleCommandCount(), 1u);
    EXPECT_FALSE(plant.lastCommandRejectReason().empty());

    // 间隔超过 250 ms（validUntil 尚远）同样制动并计 stale 一次。
    QuadrotorPlant gapPlant(makeTruth(1.0, true, true, false), config);
    for (int i = 1; i <= 10; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        gapPlant.stepTo(time);
        gapPlant.applyCommand(flightAt(time, Vec3{0.3, 0.0, 0.0}, 0.0, static_cast<std::uint64_t>(i), seconds(10.0)));
    }
    EXPECT_NEAR(gapPlant.truth().velocityEnuMps.x(), 0.3, 1e-9);
    gapPlant.stepTo(at(0.46));  // 距最后命令 260 ms > 250 ms
    EXPECT_EQ(gapPlant.staleCommandCount(), 1u);
    EXPECT_NEAR(gapPlant.truth().velocityEnuMps.x(), 0.0, 1e-9);
    gapPlant.stepTo(at(0.50));
    EXPECT_EQ(gapPlant.staleCommandCount(), 1u);
}

TEST(QuadrotorPlantTest, AutoDisarmRequiresLandedDurationAndClearsOffboard) {
    SimulationConfig config;
    config.autoDisarmAfterLanding = seconds(0.5);
    QuadrotorPlant plant(makeTruth(0.0, true, true, true), config);
    plant.stepTo(at(0.0));
    plant.stepTo(at(0.4));
    EXPECT_TRUE(plant.truth().armed);
    EXPECT_TRUE(plant.truth().offboard);
    plant.stepTo(at(0.52));
    EXPECT_FALSE(plant.truth().armed);
    EXPECT_FALSE(plant.truth().offboard);
    EXPECT_TRUE(plant.truth().landed);
    // 解锁且落地的初始状态在 1 s 后上锁（默认配置）。
    SimulationConfig defaultConfig;
    QuadrotorPlant defaultPlant(makeTruth(0.0, true, true, true), defaultConfig);
    defaultPlant.stepTo(at(0.0));
    defaultPlant.stepTo(at(0.9));
    EXPECT_TRUE(defaultPlant.truth().armed);
    defaultPlant.stepTo(at(1.02));
    EXPECT_FALSE(defaultPlant.truth().armed);
    EXPECT_FALSE(defaultPlant.truth().offboard);
}

TEST(QuadrotorPlantTest, FlightCommandDuringTakeoffClearsLandingStateAboveThreshold) {
    SimulationConfig config;
    config.maxPlantAccelerationMps2 = 3.0;
    config.autoDisarmAfterLanding = seconds(0.2);
    QuadrotorPlant plant(makeTruth(0.0, true, true, true), config);
    // 以 0.1 m/s 慢速爬升：未超过 0.12 m 前仍 landed=true，但指令爬升不应触发自动上锁。
    for (int i = 1; i <= 100; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant.stepTo(time);
        plant.applyCommand(flightAt(time, Vec3{0.0, 0.0, 0.1}, 0.0, static_cast<std::uint64_t>(i)));
    }
    EXPECT_GT(plant.truth().positionEnuM.z(), 0.12);
    EXPECT_FALSE(plant.truth().landed);
    EXPECT_TRUE(plant.truth().armed);
    EXPECT_TRUE(plant.truth().offboard);
}

// ============================================================================
// SimulationEvaluator
// ============================================================================

TEST(SimulationEvaluatorTest, AccumulatesCollisionsFlightLandingSpeedAltitudeAndDeviation) {
    const std::vector<AxisAlignedBox> boxes{
        AxisAlignedBox{Vec3{2.0, 0.0, 0.5}, Vec3{0.5, 0.5, 1.0}}};  // x [1.75,2.25], y [-0.25,0.25], z [0,1]
    const SimulationWorld world(0.0, boxes);
    SimulationEvaluator evaluator(world, 0.0);
    const auto record = [&evaluator](double t, const Vec3& position, const Vec3& velocity, bool armed, bool landed,
                                     const Vec3& target, bool targetActive) {
        TruthState truth;
        truth.time = at(t);
        truth.positionEnuM = position;
        truth.velocityEnuMps = velocity;
        truth.armed = armed;
        truth.landed = landed;
        evaluator.record(truth, target, targetActive);
    };
    record(0.0, Vec3{0.0, 0.0, 0.0}, Vec3::Zero(), true, true, Vec3{0.0, 0.0, 0.8}, false);
    record(0.1, Vec3{0.0, 0.0, 0.5}, Vec3{0.2, 0.0, 0.3}, true, false, Vec3{0.0, 0.0, 0.8}, true);
    record(0.2, Vec3{1.8, 0.0, 0.5}, Vec3{0.3, 0.0, 0.0}, true, false, Vec3{0.0, 0.0, 0.8}, true);
    record(0.3, Vec3{0.0, 0.0, 0.0}, Vec3::Zero(), true, true, Vec3{0.0, 0.0, 0.8}, true);
    record(0.4, Vec3{0.0, 0.0, 0.0}, Vec3::Zero(), false, true, Vec3{0.0, 0.0, 0.8}, false);
    const SimulationEvaluation result = evaluator.finish();
    EXPECT_EQ(result.samples, 5u);
    EXPECT_EQ(result.collisionSamples, 1u);
    EXPECT_TRUE(result.landedAfterFlight);
    EXPECT_TRUE(result.disarmedAtEnd);
    EXPECT_NEAR(result.maxSpeedMps, std::sqrt(0.2 * 0.2 + 0.3 * 0.3), 1e-12);
    EXPECT_NEAR(result.maxAltitudeM, 0.5, 1e-12);
    ASSERT_TRUE(result.maxPositionDeviationFromTargetM.has_value());
    EXPECT_NEAR(*result.maxPositionDeviationFromTargetM, std::sqrt(1.8 * 1.8 + 0.3 * 0.3), 1e-9);
    EXPECT_FALSE(result.summary.empty());
    EXPECT_NE(result.summary.find("samples=5"), std::string::npos) << result.summary;
    EXPECT_NE(result.summary.find("collisionSamples=1"), std::string::npos) << result.summary;
    EXPECT_NE(result.summary.find("landedAfterFlight=true"), std::string::npos) << result.summary;
    EXPECT_NE(result.summary.find("disarmedAtEnd=true"), std::string::npos) << result.summary;
    // finish() 可重复调用且不修改内部统计。
    const SimulationEvaluation again = evaluator.finish();
    EXPECT_EQ(again.samples, result.samples);
    EXPECT_EQ(again.collisionSamples, result.collisionSamples);
    EXPECT_EQ(again.summary, result.summary);
}

TEST(SimulationEvaluatorTest, ScoresDelayedNavigationOnlyAtMatchingTruthTimes) {
    SimulationWorld world(0.0, {});
    SimulationEvaluator evaluator(world, 0.0);
    TruthState truth;
    truth.yawEnuRad = 179.0 * kPi / 180.0;
    evaluator.record(truth, Vec3::Zero(), false);
    truth.time = at(0.02);
    truth.positionEnuM.x() = 1.0;
    evaluator.record(truth, Vec3::Zero(), false);

    NavigationState nav;
    nav.header.epoch = truth.restartEpoch;
    nav.header.valid = true;
    nav.header.sampleTime = at(0.0);
    nav.positionEnuM.x() = 0.05;
    nav.yawEnuRad = -179.0 * kPi / 180.0;
    evaluator.recordNavigation(nav);
    evaluator.recordNavigation(nav);
    nav.header.sampleTime = at(0.01);  // 两个真实采样之间，不允许最近邻冒充同帧。
    evaluator.recordNavigation(nav);
    nav.header.sampleTime = at(0.02);
    nav.frameResetEpoch = 1;
    evaluator.recordNavigation(nav);
    nav.frameResetEpoch = 0;
    nav.header.epoch += 1;
    evaluator.recordNavigation(nav);
    const auto result = evaluator.finish();
    ASSERT_TRUE(result.navigationTrack);
    const auto& track = *result.navigationTrack;
    EXPECT_EQ(track.n, 2u);
    EXPECT_EQ(track.valid, 1u);
    EXPECT_DOUBLE_EQ(track.coverage, 0.5);
    EXPECT_DOUBLE_EQ(track.passRate, 0.5);
    ASSERT_TRUE(track.rmse);
    ASSERT_TRUE(track.yaw95);
    EXPECT_NEAR(*track.rmse, 0.05, 1e-9);
    EXPECT_NEAR(*track.yaw95, 2.0, 1e-9);
    EXPECT_FALSE(track.finalXy);
}

TEST(SimulationEvaluatorTest, HandlesNoSamplesNoTargetAndGroundPenetration) {
    const SimulationWorld world(0.0, {});
    SimulationEvaluator empty(world, 0.0);
    const SimulationEvaluation emptyResult = empty.finish();
    EXPECT_EQ(emptyResult.samples, 0u);
    EXPECT_EQ(emptyResult.collisionSamples, 0u);
    EXPECT_FALSE(emptyResult.landedAfterFlight);
    EXPECT_FALSE(emptyResult.disarmedAtEnd);
    EXPECT_DOUBLE_EQ(emptyResult.maxSpeedMps, 0.0);
    EXPECT_DOUBLE_EQ(emptyResult.maxAltitudeM, 0.0);
    EXPECT_FALSE(emptyResult.maxPositionDeviationFromTargetM.has_value());
    EXPECT_NE(emptyResult.summary.find("maxPositionDeviationFromTargetM=none"), std::string::npos)
        << emptyResult.summary;

    // truth.landed=false 在低空（<0.12 m）也视为离地；最终落地并上锁。
    SimulationEvaluator evaluator(world, 0.0);
    TruthState airborne;
    airborne.time = at(0.0);
    airborne.positionEnuM = Vec3{0.0, 0.0, 0.05};
    airborne.armed = true;
    airborne.landed = false;
    evaluator.record(airborne, Vec3{0.0, 0.0, 0.8}, false);
    TruthState grounded;
    grounded.time = at(0.1);
    grounded.positionEnuM = Vec3{0.0, 0.0, 0.0};
    grounded.armed = false;
    grounded.landed = true;
    evaluator.record(grounded, Vec3{0.0, 0.0, 0.8}, false);
    const SimulationEvaluation result = evaluator.finish();
    EXPECT_EQ(result.samples, 2u);
    EXPECT_EQ(result.collisionSamples, 0u);
    EXPECT_TRUE(result.landedAfterFlight);
    EXPECT_TRUE(result.disarmedAtEnd);
    EXPECT_DOUBLE_EQ(result.maxAltitudeM, 0.05);
    EXPECT_FALSE(result.maxPositionDeviationFromTargetM.has_value());

    // z==ground 不算碰撞；严格低于地面算真值碰撞。
    SimulationEvaluator penetration(world, 0.0);
    TruthState below;
    below.time = at(0.0);
    below.positionEnuM = Vec3{0.0, 0.0, -0.001};
    below.landed = false;
    below.armed = true;
    penetration.record(below, Vec3::Zero(), false);
    TruthState onGround;
    onGround.time = at(0.02);
    onGround.positionEnuM = Vec3{0.0, 0.0, 0.0};
    onGround.landed = true;
    penetration.record(onGround, Vec3::Zero(), false);
    EXPECT_EQ(penetration.finish().collisionSamples, 1u);
}

TEST(SimulationEvaluatorTest, MaxAltitudeIsRelativeToConfiguredGround) {
    const SimulationWorld world(1.0, {});
    SimulationEvaluator evaluator(world, 1.0);
    TruthState truth;
    truth.time = at(0.0);
    truth.positionEnuM = Vec3{0.0, 0.0, 1.5};
    truth.velocityEnuMps = Vec3{0.0, 0.0, 0.4};
    truth.landed = false;
    truth.armed = true;
    evaluator.record(truth, Vec3{0.0, 0.0, 1.5}, true);
    const SimulationEvaluation result = evaluator.finish();
    EXPECT_NEAR(result.maxAltitudeM, 0.5, 1e-12);
    EXPECT_NEAR(result.maxSpeedMps, 0.4, 1e-12);
    ASSERT_TRUE(result.maxPositionDeviationFromTargetM.has_value());
    EXPECT_NEAR(*result.maxPositionDeviationFromTargetM, 0.0, 1e-12);
    EXPECT_EQ(result.collisionSamples, 0u);
}

// ============================================================================
// RecordingCommandSink / SimulationCommandSink
// ============================================================================

TEST(RecordingCommandSinkTest, DropOldestBoundedHistoryAndClosedRejects) {
    RecordingCommandSink sink(2);
    EXPECT_EQ(sink.name(), "recording");
    const SinkCapabilities capabilities = sink.capabilities();
    EXPECT_EQ(capabilities.kind, SinkKind::Recording);
    EXPECT_TRUE(capabilities.supportsYaw);
    EXPECT_FALSE(capabilities.isRealHardware);
    EXPECT_TRUE(capabilities.supportsPrestream);
    EXPECT_FALSE(sink.closed());
    const auto send = [&sink](std::uint64_t sequence) {
        return sink.send(flightAt(at(0.0), Vec3{0.1 * static_cast<double>(sequence), 0.0, 0.0}, 0.0, sequence));
    };
    EXPECT_TRUE(send(1).isOk());
    EXPECT_TRUE(send(2).isOk());
    EXPECT_TRUE(send(3).isOk());
    EXPECT_EQ(sink.sentCount(), 3u);
    EXPECT_EQ(sink.droppedCount(), 1u);
    std::vector<VelocityCommand> recorded = sink.commands();
    ASSERT_EQ(recorded.size(), 2u);
    EXPECT_EQ(recorded[0].header.sequence, 2u);
    EXPECT_EQ(recorded[1].header.sequence, 3u);
    recorded.clear();  // commands() 返回拷贝，不影响内部记录。
    EXPECT_EQ(sink.commands().size(), 2u);
    EXPECT_TRUE(send(4).isOk());
    EXPECT_EQ(sink.sentCount(), 4u);
    EXPECT_EQ(sink.droppedCount(), 2u);
    recorded = sink.commands();
    ASSERT_EQ(recorded.size(), 2u);
    EXPECT_EQ(recorded[0].header.sequence, 3u);
    EXPECT_EQ(recorded[1].header.sequence, 4u);
    sink.close();
    EXPECT_TRUE(sink.closed());
    const Status closedStatus = send(5);
    EXPECT_FALSE(closedStatus.isOk());
    EXPECT_FALSE(closedStatus.message().empty());
    EXPECT_EQ(sink.sentCount(), 4u);
    EXPECT_EQ(sink.droppedCount(), 2u);
    sink.close();
    EXPECT_TRUE(sink.closed());
    // capacity=0：记录为空，全部计入 dropped，但发送仍算已接收。
    RecordingCommandSink zero(0);
    EXPECT_TRUE(zero.send(flightAt(at(0.0), Vec3::Zero())).isOk());
    EXPECT_TRUE(zero.send(flightAt(at(0.02), Vec3::Zero())).isOk());
    EXPECT_EQ(zero.sentCount(), 2u);
    EXPECT_EQ(zero.droppedCount(), 2u);
    EXPECT_TRUE(zero.commands().empty());
}

TEST(RecordingCommandSinkTest, ConcurrentSendsAreThreadSafe) {
    RecordingCommandSink sink(50);
    constexpr int kThreads = 4;
    constexpr int kPerThread = 100;
    std::vector<std::thread> threads;
    threads.reserve(kThreads);
    for (int threadIndex = 0; threadIndex < kThreads; ++threadIndex) {
        threads.emplace_back([&sink, threadIndex] {
            for (int i = 0; i < kPerThread; ++i) {
                const auto sequence = static_cast<std::uint64_t>(threadIndex * kPerThread + i + 1);
                sink.send(flightAt(at(0.0), Vec3{static_cast<double>(threadIndex), static_cast<double>(i), 0.0}, 0.0,
                                   sequence));
            }
        });
    }
    for (auto& thread : threads) {
        thread.join();
    }
    constexpr std::uint64_t kTotal = static_cast<std::uint64_t>(kThreads * kPerThread);
    EXPECT_EQ(sink.sentCount(), kTotal);
    EXPECT_EQ(sink.droppedCount(), kTotal - 50u);
    EXPECT_EQ(sink.commands().size(), 50u);
    sink.close();
    EXPECT_TRUE(sink.closed());
}

TEST(SimulationCommandSinkTest, DelegatesToPlantBoundsHistoryAndCloses) {
    SimulationConfig config;
    config.autoDisarmAfterLanding = seconds(1.0);
    auto plant = std::make_shared<QuadrotorPlant>(makeTruth(1.0, true, true, false), config);
    SimulationCommandSink sink(plant);
    EXPECT_EQ(sink.name(), "simulation");
    const SinkCapabilities capabilities = sink.capabilities();
    EXPECT_EQ(capabilities.kind, SinkKind::Simulation);
    EXPECT_TRUE(capabilities.supportsYaw);
    EXPECT_FALSE(capabilities.isRealHardware);
    EXPECT_TRUE(capabilities.supportsPrestream);
    EXPECT_FALSE(sink.closed());
    EXPECT_EQ(sink.sentCount(), 0u);
    std::uint64_t sequence = 1;
    for (int i = 1; i <= 300; ++i) {
        const RuntimeTime time = at(0.02 * static_cast<double>(i));
        plant->stepTo(time);
        const Status status = sink.send(flightAt(time, Vec3::Zero(), 0.0, sequence++));
        ASSERT_TRUE(status.isOk()) << status.message();
    }
    EXPECT_EQ(plant->acceptedCommandCount(), 300u);
    ASSERT_EQ(plant->commandHistory().size(), 256u);
    EXPECT_EQ(plant->commandHistory().front().command.header.sequence, 45u);
    EXPECT_EQ(plant->commandHistory().back().command.header.sequence, 300u);
    EXPECT_EQ(sink.sentCount(), 300u);
    EXPECT_TRUE(plant->lastCommandRejectReason().empty());
    // plant 拒绝的命令：sink 返回错误且 sentCount 不变。
    VelocityCommand invalid = flightAt(at(6.0), Vec3::Zero(), 0.0, 900);
    invalid.header.valid = false;
    const Status rejected = sink.send(invalid);
    EXPECT_FALSE(rejected.isOk());
    EXPECT_FALSE(rejected.message().empty());
    EXPECT_EQ(sink.sentCount(), 300u);
    EXPECT_EQ(plant->acceptedCommandCount(), 300u);
    // closed 后拒发且不触碰 plant。
    sink.close();
    EXPECT_TRUE(sink.closed());
    const Status closedStatus = sink.send(flightAt(at(6.0), Vec3{0.1, 0.0, 0.0}, 0.0, 901));
    EXPECT_FALSE(closedStatus.isOk());
    EXPECT_EQ(sink.sentCount(), 300u);
    EXPECT_EQ(plant->acceptedCommandCount(), 300u);
    sink.close();
    EXPECT_THROW(SimulationCommandSink(std::shared_ptr<QuadrotorPlant>{}), std::invalid_argument);
}

// ============================================================================
// SimulationScenario loader
// ============================================================================

std::string readTextFile(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    return buffer.str();
}

void expectScenarioError(const std::filesystem::path& directory, const std::string& yaml,
                         const std::string& expectedKeySubstring) {
    const std::filesystem::path path = directory / "bad_scenario.yaml";
    writeTextFile(path, yaml);
    try {
        (void)loadSimulationScenario(path);
        ADD_FAILURE() << "expected SimulationScenarioError for: " << yaml;
    } catch (const SimulationScenarioError& error) {
        const std::string message = error.what();
        EXPECT_NE(message.find("bad_scenario.yaml"), std::string::npos) << message;
        if (!expectedKeySubstring.empty()) {
            EXPECT_NE(message.find(expectedKeySubstring), std::string::npos) << message;
        }
    }
}

TEST(SimulationScenarioTest, LoadsHoverAndObstacleScenarios) {
    const std::filesystem::path root = onboardRoot();
    const SimulationScenario hover = loadSimulationScenario(root / "config" / "scenarios" / "hover.yaml");
    EXPECT_EQ(hover.simulation.scenarioName, "hover");
    EXPECT_DOUBLE_EQ(hover.simulation.durationS, 30.0);
    EXPECT_DOUBLE_EQ(hover.simulation.groundHeightM, 0.0);
    EXPECT_TRUE(hover.boxes.empty());
    EXPECT_EQ(hover.simulation.seed, 27u);
    EXPECT_TRUE(hover.simulation.noiseEnabled);
    EXPECT_DOUBLE_EQ(hover.simulation.navPositionSigmaM, 0.01);
    EXPECT_DOUBLE_EQ(hover.simulation.navVelocitySigmaMps, 0.01);
    EXPECT_DOUBLE_EQ(hover.simulation.navYawSigmaRad, 0.005);
    EXPECT_DOUBLE_EQ(hover.simulation.tmfDropoutProbability, 0.0);
    EXPECT_EQ(hover.simulation.telemetryLatency.count(), milliseconds(20).count());
    EXPECT_EQ(hover.simulation.tmfLatency.count(), milliseconds(60).count());
    EXPECT_DOUBLE_EQ(hover.simulation.tmfJitterMs, 10.0);
    EXPECT_TRUE(hover.simulation.autoArmAfterPrestream);
    EXPECT_EQ(hover.simulation.autoArmPrestream.count(), seconds(2.0).count());
    EXPECT_EQ(hover.simulation.autoDisarmAfterLanding.count(), seconds(1.0).count());
    EXPECT_DOUBLE_EQ(hover.simulation.maxPlantAccelerationMps2, 3.0);

    const SimulationScenario obstacle =
        loadSimulationScenario(root / "config" / "scenarios" / "obstacle.yaml");
    EXPECT_EQ(obstacle.simulation.scenarioName, "obstacle");
    EXPECT_DOUBLE_EQ(obstacle.simulation.durationS, 30.0);
    ASSERT_EQ(obstacle.boxes.size(), 1u);
    EXPECT_NEAR(obstacle.boxes[0].centerEnuM.x(), 2.0, 1e-12);
    EXPECT_NEAR(obstacle.boxes[0].centerEnuM.y(), 0.0, 1e-12);
    EXPECT_NEAR(obstacle.boxes[0].centerEnuM.z(), 0.5, 1e-12);
    EXPECT_NEAR(obstacle.boxes[0].sizeM.x(), 0.4, 1e-12);
    EXPECT_NEAR(obstacle.boxes[0].sizeM.y(), 0.4, 1e-12);
    EXPECT_NEAR(obstacle.boxes[0].sizeM.z(), 1.0, 1e-12);
    EXPECT_EQ(obstacle.simulation.seed, 28u);
}

TEST(SimulationScenarioTest, AppliesDefaultsAndAllOverrides) {
    TempDir temp;
    const std::filesystem::path minimal = temp.path() / "minimal.yaml";
    writeTextFile(minimal, "schema: 1\n");
    const SimulationScenario defaults = loadSimulationScenario(minimal);
    const SimulationConfig reference;
    EXPECT_EQ(defaults.simulation.scenarioName, reference.scenarioName);
    EXPECT_DOUBLE_EQ(defaults.simulation.durationS, reference.durationS);
    EXPECT_DOUBLE_EQ(defaults.simulation.groundHeightM, reference.groundHeightM);
    EXPECT_EQ(defaults.simulation.seed, reference.seed);
    EXPECT_EQ(defaults.simulation.noiseEnabled, reference.noiseEnabled);
    EXPECT_EQ(defaults.simulation.telemetryLatency.count(), reference.telemetryLatency.count());
    EXPECT_EQ(defaults.simulation.tmfLatency.count(), reference.tmfLatency.count());
    EXPECT_DOUBLE_EQ(defaults.simulation.tmfJitterMs, reference.tmfJitterMs);
    EXPECT_TRUE(defaults.boxes.empty());

    const std::filesystem::path full = temp.path() / "full.yaml";
    writeTextFile(full, R"YAML(
schema: 1
name: custom-scenario
duration_s: 12.5
world:
  ground_height_m: 0.25
  boxes:
    - center_enu_m: [1.5, -2.0, 0.75]
      size_m: [0.5, 0.25, 1.5]
    - center_enu_m: [3.0, 1.0, 0.2]
      size_m: [0.1, 0.2, 0.3]
sensor:
  seed: 123
  noise_enabled: false
  nav_position_sigma_m: 0.02
  nav_velocity_sigma_mps: 0.03
  nav_yaw_sigma_rad: 0.04
  tmf_dropout_probability: 0.25
  telemetry_latency_ms: 12.5
  tmf_latency_ms: 33
  tmf_jitter_ms: 4.5
  auto_arm_after_prestream: false
  auto_arm_prestream_s: 1.25
  auto_disarm_after_landing_s: 2.5
  max_plant_acceleration_mps2: 1.5
)YAML");
    const SimulationScenario scenario = loadSimulationScenario(full);
    EXPECT_EQ(scenario.simulation.scenarioName, "custom-scenario");
    EXPECT_DOUBLE_EQ(scenario.simulation.durationS, 12.5);
    EXPECT_DOUBLE_EQ(scenario.simulation.groundHeightM, 0.25);
    ASSERT_EQ(scenario.boxes.size(), 2u);
    EXPECT_NEAR(scenario.boxes[1].centerEnuM.x(), 3.0, 1e-12);
    EXPECT_NEAR(scenario.boxes[1].sizeM.z(), 0.3, 1e-12);
    EXPECT_EQ(scenario.simulation.seed, 123u);
    EXPECT_FALSE(scenario.simulation.noiseEnabled);
    EXPECT_DOUBLE_EQ(scenario.simulation.navPositionSigmaM, 0.02);
    EXPECT_DOUBLE_EQ(scenario.simulation.navVelocitySigmaMps, 0.03);
    EXPECT_DOUBLE_EQ(scenario.simulation.navYawSigmaRad, 0.04);
    EXPECT_DOUBLE_EQ(scenario.simulation.tmfDropoutProbability, 0.25);
    EXPECT_EQ(scenario.simulation.telemetryLatency.count(), 12500000LL);
    EXPECT_EQ(scenario.simulation.tmfLatency.count(), milliseconds(33).count());
    EXPECT_DOUBLE_EQ(scenario.simulation.tmfJitterMs, 4.5);
    EXPECT_FALSE(scenario.simulation.autoArmAfterPrestream);
    EXPECT_EQ(scenario.simulation.autoArmPrestream.count(), 1250000000LL);
    EXPECT_EQ(scenario.simulation.autoDisarmAfterLanding.count(), 2500000000LL);
    EXPECT_DOUBLE_EQ(scenario.simulation.maxPlantAccelerationMps2, 1.5);

    // 只覆盖 world/sensor 部分字段：其余字段保持默认值；读取结果可直接构造 SimulationWorld。
    const std::filesystem::path partial = temp.path() / "partial.yaml";
    writeTextFile(partial, R"YAML(
schema: 1
world:
  ground_height_m: -0.5
  boxes:
    - center_enu_m: [0.0, 0.0, 0.0]
      size_m: [1.0, 1.0, 1.0]
sensor:
  seed: 9
)YAML");
    const SimulationScenario partialScenario = loadSimulationScenario(partial);
    EXPECT_DOUBLE_EQ(partialScenario.simulation.groundHeightM, -0.5);
    EXPECT_EQ(partialScenario.simulation.seed, 9u);
    EXPECT_EQ(partialScenario.simulation.durationS, reference.durationS);
    EXPECT_EQ(partialScenario.simulation.scenarioName, reference.scenarioName);
    EXPECT_NO_THROW(SimulationWorld(partialScenario.simulation.groundHeightM, partialScenario.boxes));
}

TEST(SimulationScenarioTest, RejectsInvalidSchemaKeysAndTypes) {
    TempDir temp;
    const std::filesystem::path& dir = temp.path();
    expectScenarioError(dir, "schema: 2\n", "schema");
    expectScenarioError(dir, "name: missing-schema\n", "schema");
    expectScenarioError(dir, "schema: 1\nfoo: 1\n", "foo");
    expectScenarioError(dir, "schema: 1\nname: a\nname: b\n", "duplicate key");
    expectScenarioError(dir, "schema: 1\nsensor:\n  bogus: 1\n", "bogus");
    expectScenarioError(dir, "schema: 1\nworld:\n  ceiling_m: 3\n", "ceiling_m");
    expectScenarioError(dir, "schema: 1\nworld: 3\n", "world");
    expectScenarioError(dir, "schema: 1\nworld:\n  boxes: {}\n", "world.boxes");
    expectScenarioError(dir, "schema: 1\nsensor: 3\n", "sensor");
    expectScenarioError(dir, "schema: 1\nname:\n", "name");
    expectScenarioError(dir, "schema: 1\nname: \"\"\n", "name");
    expectScenarioError(dir, "schema: [1\n", "bad_scenario.yaml");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - center_enu_m: [0, 0, 0.5]
      size_m: [1, 0, 1]
)YAML", "size_m");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - center_enu_m: [0, 0, 0.5]
      size_m: [1, -0.2, 1]
)YAML", "size_m");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - center_enu_m: [0, 0]
      size_m: [1, 1, 1]
)YAML", "center_enu_m");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - center_enu_m: [0, .nan, 0]
      size_m: [1, 1, 1]
)YAML", "center_enu_m");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - size_m: [1, 1, 1]
)YAML", "center_enu_m");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - center_enu_m: [0, 0, 0]
      center_enu_m: [0, 0, 0]
      size_m: [1, 1, 1]
)YAML", "duplicate key");
    expectScenarioError(dir, R"YAML(
schema: 1
world:
  boxes:
    - center_enu_m: [0, 0, 0]
      size_m: [1, 1, 1]
      foo: 1
)YAML", "foo");
    expectScenarioError(dir, "schema: 1\nduration_s: 0\n", "duration_s");
    expectScenarioError(dir, "schema: 1\nduration_s: -1\n", "duration_s");
    expectScenarioError(dir, "schema: 1\nduration_s: .nan\n", "duration_s");
    expectScenarioError(dir, "schema: 1\nworld:\n  ground_height_m: .inf\n", "world.ground_height_m");
    expectScenarioError(dir, "schema: 1\nsensor:\n  seed: -1\n", "sensor.seed");
    expectScenarioError(dir, "schema: 1\nsensor:\n  seed: 4294967296\n", "sensor.seed");
    expectScenarioError(dir, "schema: 1\nsensor:\n  seed: 1.5\n", "sensor.seed");
    expectScenarioError(dir, "schema: 1\nsensor:\n  noise_enabled: yes\n", "noise_enabled");
    expectScenarioError(dir, "schema: 1\nsensor:\n  nav_position_sigma_m: -0.1\n", "nav_position_sigma_m");
    expectScenarioError(dir, "schema: 1\nsensor:\n  nav_velocity_sigma_mps: -0.1\n", "nav_velocity_sigma_mps");
    expectScenarioError(dir, "schema: 1\nsensor:\n  nav_yaw_sigma_rad: .nan\n", "nav_yaw_sigma_rad");
    expectScenarioError(dir, "schema: 1\nsensor:\n  tmf_dropout_probability: 1.5\n", "tmf_dropout_probability");
    expectScenarioError(dir, "schema: 1\nsensor:\n  tmf_dropout_probability: -0.1\n", "tmf_dropout_probability");
    expectScenarioError(dir, "schema: 1\nsensor:\n  telemetry_latency_ms: -1\n", "telemetry_latency_ms");
    expectScenarioError(dir, "schema: 1\nsensor:\n  tmf_latency_ms: -1\n", "tmf_latency_ms");
    expectScenarioError(dir, "schema: 1\nsensor:\n  tmf_jitter_ms: -1\n", "tmf_jitter_ms");
    expectScenarioError(dir, "schema: 1\nsensor:\n  auto_arm_prestream_s: -0.5\n", "auto_arm_prestream_s");
    expectScenarioError(dir, "schema: 1\nsensor:\n  auto_disarm_after_landing_s: -0.5\n",
                        "auto_disarm_after_landing_s");
    expectScenarioError(dir, "schema: 1\nsensor:\n  max_plant_acceleration_mps2: 0\n",
                        "max_plant_acceleration_mps2");
    expectScenarioError(dir, "schema: 1\nsensor:\n  auto_arm_after_prestream: maybe\n",
                        "auto_arm_after_prestream");
    // 文件不存在。
    EXPECT_THROW(loadSimulationScenario(dir / "missing.yaml"), SimulationScenarioError);
    // hover/obstacle 文件确实存在且可读（避免 fixture 缺失被误判通过）。
    EXPECT_FALSE(readTextFile(onboardRoot() / "config" / "scenarios" / "hover.yaml").empty());
}

}  // namespace boomBirds
