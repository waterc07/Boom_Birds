#include "application/RecoveryReplay.hpp"

#include "application/CommandLine.hpp"
#include "application/OfflineData.hpp"

#include <cmath>
#include <sstream>
#include <stdexcept>

namespace boomBirds::app {

RecoveryReplay::RecoveryReplay(const std::string& file, std::uint64_t epoch, bool simulation)
    : epoch_(epoch), supervisor_(navigation::RecoveryGeometry{}) {
    const auto root = YAML::LoadFile(file);
    const auto samples = root["samples"];
    if (root["schema"].as<std::string>() != "bb.recovery.v1" || root["epoch"].as<std::uint64_t>() != epoch ||
        !samples.IsSequence() || samples.size() == 0) {
        throw std::invalid_argument("expected bb.recovery.v1, matching epoch and non-empty samples");
    }
    if (root["rangeSource"]) {
        if (!simulation || root["rangeSource"].as<std::string>() != "simulated_nadir") {
            throw std::invalid_argument("rangeSource must be simulated_nadir in simulation only");
        }
        simulatedRange_ = true;
        recording_ = root;
        recording_.remove("rangeSource");
    }
    const auto geometry = root["geometry"];
    navigation::RecoveryGeometry route;
    route.home = offline::readVector<2>(geometry["home"]);
    route.entry = offline::readVector<2>(geometry["entry"]);
    route.approach = offline::readVector<2>(geometry["approach"]);
    route.dockZ = geometry["dockZ"].as<double>();
    route.cruiseZ = geometry["cruiseZ"].as<double>();
    route.homeYawRad = geometry["homeYawRad"].as<double>();
    route.shortRoute = geometry["shortRoute"].as<bool>();
    if (!std::isfinite(route.homeYawRad) || !std::isfinite(route.dockZ) ||
        !std::isfinite(route.cruiseZ) || route.cruiseZ <= route.dockZ) {
        throw std::invalid_argument("invalid recovery geometry");
    }
    supervisor_ = navigation::RecoverySupervisor(route);
    for (const auto& row : samples) {
        Sample sample;
        sample.time = offline::readTime(row["timeNs"]);
        if (!samples_.empty() && sample.time <= samples_.back().time) {
            throw std::invalid_argument("recovery samples must have strictly increasing timeNs");
        }
        if (row["gyroRadps"] || row["accelMps2"]) {
            sample.imu = navigation::ImuSample{sample.time, offline::readVector<3>(row["gyroRadps"]),
                                               offline::readVector<3>(row["accelMps2"])};
        }
        if (row["rangeM"]) {
            if (simulatedRange_) {
                throw std::invalid_argument("cannot combine rangeM with simulated_nadir");
            }
            sample.rangeM = row["rangeM"].as<double>();
            if (!std::isfinite(*sample.rangeM) || *sample.rangeM < 0) {
                throw std::invalid_argument("invalid rangeM");
            }
        }
        sample.flow = row["flow"].as<bool>(false);
        sample.vioLost = row["vioLost"].as<bool>(false);
        sample.probeReady = row["probeReady"].as<bool>(false);
        sample.relockReady = row["relockReady"].as<bool>(false);
        sample.vioRecovered = row["vioRecovered"].as<bool>(false);
        sample.fix = row["fix"].as<bool>(false);
        sample.tag = row["tag"].as<bool>(false);
        sample.coupled = row["coupled"].as<bool>(false);
        samples_.push_back(std::move(sample));
    }
}

void RecoveryReplay::supplyRange(RuntimeTime now, double rangeM) {
    // 只给本拍采样，不能把新测距回填给已经过去的 IMU 样本。
    if (!simulatedRange_ || !std::isfinite(rangeM) || rangeM < 0.0) {
        return;
    }
    for (auto index = next_; index < samples_.size() && samples_[index].time <= now; ++index) {
        if (samples_[index].time == now) {
            samples_[index].rangeM = rangeM;
            recording_["samples"][index]["rangeM"] = rangeM;
        }
    }
}

std::string RecoveryReplay::recordedInputs() const {
    return YAML::Dump(recording_);
}

navigation::RecoveryDecision RecoveryReplay::observe(const StateSnapshot& snapshot, Duration navigationTimeout, Duration telemetryTimeout) {
    if (snapshot.cycleIndex <= lastCycle_) {
        return {};
    }
    lastCycle_ = snapshot.cycleIndex;
    const auto now = snapshot.cycleTime;
    const auto& nav = snapshot.navigation;
    const auto& telemetry = snapshot.telemetry;
    if (!snapshot.hasNavigation || !snapshot.hasTelemetry || !telemetry.linkConnected ||
        !nav.header.valid || !telemetry.header.valid || nav.header.epoch != epoch_ ||
        telemetry.header.epoch != epoch_ || !nav.header.isFresh(now, navigationTimeout) ||
        !telemetry.header.isFresh(now, telemetryTimeout)) {
        // 断流由原会话处理，缺测周期不缓存冲击或重定位事件。
        while (next_ < samples_.size() && samples_[next_].time <= now) {
            ++next_;
        }
        return {};
    }
    if (frame_ != nav.frameResetEpoch || boot_ != telemetry.px4RestartEpoch) {
        supervisor_.reset();
        shock_.reset();
        input_ = {};
        frame_ = nav.frameResetEpoch;
        boot_ = telemetry.px4RestartEpoch;
    }
    input_.now = now;
    input_.navigation = nav;
    input_.armed = telemetry.armed;
    input_.offboard = telemetry.offboard;
    input_.tofBrake = snapshot.guardBlocked;
    input_.bypassActive = snapshot.avoidanceMode == "detour";
    input_.vioLost = false;
    input_.probeReady = false;
    input_.relockEvidenceReady = false;
    input_.vioRecovered = false;
    input_.rangeToGroundM.reset();
    std::vector<navigation::ImuSample> imu;
    while (next_ < samples_.size() && samples_[next_].time <= now) {
        const auto& sample = samples_[next_++];
        if (sample.imu) {
            imu.push_back(*sample.imu);
        }
        if (sample.rangeM) {
            input_.lastAlt = sample.time;
            input_.rangeToGroundM = sample.rangeM;
        }
        if (sample.flow) {
            input_.lastFlow = sample.time;
        }
        if (sample.fix) {
            input_.lastFix = sample.time;
        }
        if (sample.tag) {
            input_.lastTag = sample.time;
        }
        if (sample.coupled) {
            input_.lastCoupled = sample.time;
        }
        if (sample.vioRecovered) {
            input_.lastVio = sample.time;
        }
        input_.vioLost |= sample.vioLost;
        input_.probeReady |= sample.probeReady;
        input_.relockEvidenceReady |= sample.relockReady;
        input_.vioRecovered |= sample.vioRecovered;
    }
    const auto observed = shock_.detect(now, imu);
    input_.shockImpact = observed.event == navigation::ShockEvent::Impact;
    input_.shockQuiet = observed.quiet;
    const auto decision = supervisor_.step(input_);
    if (decision.phaseChanged || observed.event != navigation::ShockEvent::None || !decision.events.empty()) {
        std::ostringstream line;
        line << "{\"timeNs\":" << now.nanoseconds() << ",\"phase\":\"" << navigation::toString(decision.phase)
             << "\",\"shock\":\"" << navigation::toString(observed.event) << "\",\"reason\":\""
             << jsonEscape(decision.reason) << "\",\"resetRequested\":" << std::boolalpha
             << decision.requestNavigationReset << ",\"returnRequested\":" << decision.requestReturn
             << ",\"abort\":" << decision.abort << ",\"targetEnuM\":[" << decision.goal.x() << ','
             << decision.goal.y() << ',' << decision.targetZ << "],\"allowedSpeedMps\":"
             << decision.allowedSpeedMps << "}\n";
        trace_ += line.str();
    }
    return decision;
}

}  // namespace boomBirds::app
