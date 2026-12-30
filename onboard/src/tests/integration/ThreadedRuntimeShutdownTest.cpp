#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "common/types/DomainTypes.hpp"
#include "config/ConfigLoader.hpp"
#include "hal/interface/ICommandSink.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/MissionSources.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"
#include "runtime/clock/RealClock.hpp"

namespace {

using namespace boomBirds;
using namespace std::chrono_literals;

class BlockingRecordingSink final : public ICommandSink {
public:
    std::string name() const override { return "blocking_test_recording"; }
    SinkCapabilities capabilities() const override {
        return SinkCapabilities{SinkKind::Recording, true, false, true};
    }
    Status send(const VelocityCommand&) override {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++calls_;
            entered_ = true;
        }
        cv_.notify_all();
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [this] { return released_; });
        ++completed_;
        return Status::ok();
    }
    void close() override {
        std::lock_guard<std::mutex> lock(mutex_);
        closed_ = true;
        released_ = true;
        cv_.notify_all();
    }

    bool waitUntilEntered(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mutex_);
        return cv_.wait_for(lock, timeout, [this] { return entered_; });
    }
    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            released_ = true;
        }
        cv_.notify_all();
    }
    std::uint64_t calls() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return calls_;
    }
    bool released() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return released_;
    }

private:
    mutable std::mutex mutex_;
    std::condition_variable cv_;
    std::uint64_t calls_{0};
    std::uint64_t completed_{0};
    bool entered_{false};
    bool released_{false};
    bool closed_{false};
};

TmfRawFrame makeEmptyTmf(RuntimeTime now) {
    TmfRawFrame frame;
    frame.header.sampleTime = now;
    frame.header.receiveTime = now;
    frame.header.publishTime = now;
    frame.header.epoch = 1;
    frame.header.valid = true;
    frame.zonesPerSide = 32;
    frame.encoding = TmfEncoding::SlantMillimeters;
    frame.sourceKind = TmfSourceKind::Simulated;
    frame.encodedValues.assign(32 * 32, 0.0f);
    frame.zoneValidMask.assign(32 * 32, 1);
    frame.noReturnConfirmed = true;
    return frame;
}

TEST(ThreadedRuntimeShutdownTest, BlockedSinkDoesNotBlockControlAndStopDoesNotUseAfterFree) {
    const std::filesystem::path root = BB_ONBOARD_SOURCE_DIR;
    config::ApplicationConfig appConfig =
        config::loadApplicationConfig(root / "config/runtime/onboard.yaml", config::ApplicationMode::Onboard);
    const std::filesystem::path output = std::filesystem::temp_directory_path() /
                                         ("bb_threaded_shutdown_" + std::to_string(static_cast<long long>(::getpid())));
    std::error_code ec;
    std::filesystem::remove_all(output, ec);
    std::filesystem::create_directories(output, ec);
    appConfig.logging.directory = (output / "logs").string();
    appConfig.logging.console = false;

    const MissionDefinition mission = loadMissionDefinition(appConfig.missionFile);
    auto clock = std::make_shared<RealClock>();
    auto sink = std::make_shared<BlockingRecordingSink>();
    auto source = std::make_unique<ConfigMissionSource>(mission);

    FlightRuntimeOptions options;
    options.config = appConfig;
    options.mode = config::ApplicationMode::Onboard;
    options.manualMode = false;
    options.clock = clock;
    options.sink = sink;
    options.missionSource = std::move(source);
    options.logFileName = "threaded.jsonl";

    FlightRuntime runtime(std::move(options));
    ASSERT_TRUE(runtime.initialize().isOk());
    ASSERT_TRUE(runtime.start().isOk());

    std::atomic<bool> feederStop{false};
    std::thread feeder([&] {
        while (!feederStop.load()) {
            const RuntimeTime now = clock->now();
            VehicleTelemetry telemetry;
            telemetry.header.sampleTime = now;
            telemetry.header.receiveTime = now;
            telemetry.header.publishTime = now;
            telemetry.header.epoch = clock->epoch();
            telemetry.header.valid = true;
            telemetry.attitudeBodyFluToWorldEnu = Quaternion::Identity();
            telemetry.linkConnected = true;
            telemetry.armed = false;
            telemetry.offboard = false;
            telemetry.landedKnown = true;
            telemetry.landed = true;
            runtime.submitTelemetry(telemetry);

            NavigationState navigation;
            navigation.header = telemetry.header;
            navigation.positionEnuM = mission.homePositionEnuM;
            navigation.attitudeBodyFluToWorldEnu = Quaternion::Identity();
            runtime.submitNavigation(navigation);
            runtime.submitTmf(makeEmptyTmf(now));
            std::this_thread::sleep_for(20ms);
        }
    });

    ASSERT_TRUE(sink->waitUntilEntered(3000ms)) << "output thread never reached the blocking sink";
    const std::uint64_t cyclesBefore = runtime.counters().controlCycles;
    std::this_thread::sleep_for(200ms);
    const std::uint64_t cyclesAfter = runtime.counters().controlCycles;
    EXPECT_GT(cyclesAfter, cyclesBefore) << "control loop must keep running while sink send is blocked";
    EXPECT_GT(sink->calls(), 0U);

    // stop() must not return while the sink callback is still running (otherwise callback members are destroyed).
    std::future<void> stopping = std::async(std::launch::async, [&] { runtime.stop(); });
    const auto notYet = stopping.wait_for(150ms);
    EXPECT_EQ(notYet, std::future_status::timeout) << "stop returned while callback still blocked in sink";
    sink->release();
    EXPECT_EQ(stopping.wait_for(6000ms), std::future_status::ready)
        << "stop did not complete after sink released (possible deadlock)";
    feederStop.store(true);
    feeder.join();
    EXPECT_TRUE(sink->released());
    runtime.stop();  // idempotent
    std::filesystem::remove_all(output, ec);
}

}  // namespace
