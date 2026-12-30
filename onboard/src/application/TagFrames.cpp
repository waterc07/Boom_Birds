#include "application/TagFrames.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <stdexcept>

#include "application/OfflineData.hpp"
#include "application/TagReplay.hpp"

namespace boomBirds::app::offline {

TagFrames::TagFrames(const std::string& cameraFile, const MissionDefinition& mission, FlightRuntimeOptions& setup)
    : camera_(readCamera(cameraFile)) {
    if (!mission.task || mission.route) {
        throw std::invalid_argument("--tag-camera requires a tag_landing task");
    }
    maxAge_ = seconds(mission.task->tag.timeoutS);
    TagTaskRuntimeConfig timing;
    timing.velocityMode = true;
    timing.prestreamS = std::max(timing.prestreamS, setup.config.output.minPrestream.count() * 1e-9);
    timing.expectedBoardIdentity = "tag36h11:" + std::to_string(camera_.tagId);
    setup.tagReplay = timing;
    setup.tagStep = [this](const StateSnapshot& state, std::uint64_t sent, bool aligned) {
        return sample(state, sent, aligned);
    };
}

void TagFrames::append(TagFrame frame, std::ostream& stream) {
    stream << std::setprecision(17) << "{\"schema\":\"bb.nadir.v1\",\"epoch\":1,\"timeNs\":"
           << frame.stamp.nanoseconds() << ",\"nativeLand\":" << std::boolalpha << frame.nativeLand;
    if (frame.rangeM) {
        stream << ",\"rangeM\":" << *frame.rangeM;
    }
    if (frame.observation) {
        const auto& tag = *frame.observation;
        stream << ",\"tagId\":" << tag.tagId << ",\"corners\":[";
        for (std::size_t i = 0; i < tag.corners.size(); ++i) {
            stream << (i ? ",[" : "[") << tag.corners[i].x() << ',' << tag.corners[i].y() << ']';
        }
        stream << ']';
    }
    stream << "}\n";
    if (!stream) {
        throw std::runtime_error("failed to record tag frames");
    }
    frames_.push_back(std::move(frame));
}

void TagFrames::load(const std::string& file, std::uint64_t epoch) {
    std::ifstream stream(file);
    for (std::string line; std::getline(stream, line);) {
        const auto row = YAML::Load(line);
        TagFrame frame;
        frame.stamp = readTime(row["timeNs"]);
        if (row["schema"].as<std::string>() != "bb.nadir.v1" ||
            row["epoch"].as<std::uint64_t>() != epoch ||
            (!frames_.empty() && frame.stamp <= frames_.back().stamp)) {
            throw std::invalid_argument("invalid tag frame schema, epoch or timestamp");
        }
        frame.nativeLand = row["nativeLand"].as<bool>();
        if (row["rangeM"]) {
            frame.rangeM = row["rangeM"].as<double>();
            if (!std::isfinite(*frame.rangeM) || *frame.rangeM < 0) {
                throw std::invalid_argument("invalid nadir range");
            }
        }
        if (row["corners"] || row["tagId"]) {
            if (!row["corners"].IsSequence() || row["corners"].size() != 4) {
                throw std::invalid_argument("expected four tag corners");
            }
            TagObservation tag{frame.stamp, "down", "april_tag", "tag36h11", row["tagId"].as<int>(), {}};
            for (std::size_t i = 0; i < tag.corners.size(); ++i) {
                tag.corners[i] = readVector<2>(row["corners"][i]);
            }
            frame.observation = std::move(tag);
        }
        frames_.push_back(std::move(frame));
    }
    if (stream.bad() || frames_.empty()) {
        throw std::invalid_argument("missing or unreadable tag frames");
    }
}

TagTaskInput TagFrames::sample(const StateSnapshot& state, std::uint64_t sent, bool aligned) {
    const auto& nav = state.navigation;
    const auto& telemetry = state.telemetry;
    const auto now = state.cycleTime;
    TagTaskInput input;
    input.now = now;
    input.connected = state.hasTelemetry && telemetry.header.valid && telemetry.linkConnected;
    input.statusAgeS = (now - telemetry.header.sampleTime).count() * 1e-9;
    input.bootEpoch = telemetry.px4RestartEpoch;
    input.armed = telemetry.armed;
    input.landedKnown = state.hasTelemetry && telemetry.landedKnown;
    input.landed = !input.landedKnown ? TagLandedState::Unknown
                                      : (telemetry.landed ? TagLandedState::Ground : TagLandedState::Air);
    input.modeDetail = telemetry.offboard ? "offboard" : "manual";
    input.poseAgeS = (now - nav.header.sampleTime).count() * 1e-9;
    input.navigationValid = state.hasNavigation && nav.header.valid;
    input.yawValid = input.navigationValid && std::isfinite(nav.yawEnuRad);
    input.positionEnuM = nav.positionEnuM;
    input.velocityEnuMps = nav.velocityEnuMps;
    input.yawEnuRad = nav.yawEnuRad;
    input.alignmentValid = aligned;
    input.sensorsReady = input.navigationValid && input.connected;
    if (sent > previousSent_) {
        lastSent_ = now;
    }
    previousSent_ = sent;
    input.sending = lastSent_ && now - *lastSent_ <= milliseconds(100);

    // 仿真导航与遥测同一曝光时刻。匹配失败不可套用上一帧或未来帧的角点。
    const auto stamp = nav.header.sampleTime;
    while (!frames_.empty() && frames_.front().stamp < stamp) {
        frames_.pop_front();
    }
    input.landingInputsReady = input.sensorsReady && !frames_.empty() && frames_.front().stamp == stamp &&
                               stamp == telemetry.header.sampleTime && stamp <= now && now - stamp <= maxAge_ &&
                               frames_.front().rangeM.has_value();
    if (input.landingInputsReady) {
        const auto& frame = frames_.front();
        if (frame.nativeLand && !telemetry.offboard) {
            input.modeDetail = "auto:land";
        }
        if (frame.observation) {
            const CapturePose pose{stamp, nav.positionEnuM, nav.yawEnuRad, frame.rangeM, stamp};
            input.tagFix = projectNadirTag(camera_, *frame.observation, pose, now, maxAge_);
        }
    }
    return input;
}

}  // namespace boomBirds::app::offline
