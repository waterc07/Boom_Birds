#include "application/TagReplay.hpp"
#include "application/RuntimeSummary.hpp"
#include "hal/common/RecordingCommandSink.hpp"
#include "mission/MissionSources.hpp"
#include "runtime/FlightRuntime/FlightRuntime.hpp"
#include "runtime/clock/ReplayClock.hpp"
#include "application/OfflineData.hpp"
#include "mission/MissionLoader.hpp"
#include "mission/tasks/TagObservation.hpp"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <string>

namespace boomBirds::app::offline {
NadirCamera readCamera(const std::string& path) {
    const auto node = YAML::LoadFile(path);
    if (node["model"].as<std::string>() != "simulated_nadir") {
        throw std::invalid_argument("only simulated_nadir is supported");
    }
    NadirCamera camera{node["width"].as<int>(), node["height"].as<int>(),
                       node["fx"].as<double>(), node["fy"].as<double>(),
                       node["cx"].as<double>(), node["cy"].as<double>(), node["tagId"].as<int>(),
                       node["tagSideM"].as<double>(), node["maxSideErrorM"].as<double>()};
    camera.validate();
    return camera;
}

namespace {

std::optional<TagLandingFixInput> pairedFix(const YAML::Node& row, const TagTaskInput& input,
                                           const NadirCamera& camera, Duration maxAge) {
    const auto detections = row["detections"];
    if (!detections || !input.navigationValid || !input.yawValid || !input.alignmentValid ||
        !row["rangeM"] || !row["rangeTimeNs"]) {
        return std::nullopt;
    }
    if (!detections.IsSequence()) {
        throw std::invalid_argument("detections must be an array");
    }
    std::optional<TagObservation> match;
    for (const auto& item : detections) {
        TagObservation tag;
        tag.source = item["source"].as<std::string>();
        tag.detector = item["detector"].as<std::string>();
        tag.family = item["label"].as<std::string>();
        tag.tagId = item["tagId"].as<int>();
        if (tag.source != "down" || tag.tagId != camera.tagId || tag.family != "tag36h11") {
            continue;
        }
        if (match || !item["corners"].IsSequence() || item["corners"].size() != 4) {
            return std::nullopt;
        }
        tag.stamp = readTime(item["sampleTimestampNs"]);
        for (std::size_t i = 0; i < tag.corners.size(); ++i) {
            tag.corners[i] = readVector<2>(item["corners"][i]);
        }
        match = std::move(tag);
    }
    if (!match) {
        return std::nullopt;
    }
    const CapturePose pose{readTime(row["poseTimeNs"]), input.positionEnuM, input.yawEnuRad,
                           row["rangeM"].as<double>(), readTime(row["rangeTimeNs"])};
    return projectNadirTag(camera, *match, pose, input.now, maxAge);
}

TagTaskInput readInput(const YAML::Node& row) {
    TagTaskInput input;
    input.now = readTime(row["timeNs"]);
    input.sessionId = row["sessionId"].as<std::uint64_t>();
    input.bootEpoch = row["bootEpoch"].as<std::uint64_t>();
    input.connected = row["connected"].as<bool>();
    input.armed = row["armed"].as<bool>();
    input.modeDetail = row["mode"].as<std::string>();
    const auto landed = row["landed"].as<std::string>();
    if (landed != "ground" && landed != "air" && landed != "unknown") {
        throw std::invalid_argument("invalid landed state");
    }
    input.landedKnown = landed != "unknown";
    input.landed = !input.landedKnown ? TagLandedState::Unknown
                                     : (landed == "ground" ? TagLandedState::Ground : TagLandedState::Air);
    const auto poseTime = readTime(row["poseTimeNs"]);
    const auto statusTime = readTime(row["statusTimeNs"]);
    if (poseTime > input.now || statusTime > input.now) {
        throw std::invalid_argument("future pose or status");
    }
    input.statusAgeS = (input.now - statusTime).count() * 1e-9;
    input.poseAgeS = (input.now - poseTime).count() * 1e-9;
    input.positionEnuM = readVector<3>(row["positionEnuM"]);
    input.velocityEnuMps = readVector<3>(row["velocityEnuMps"]);
    input.yawEnuRad = row["yawEnuRad"].as<double>();
    input.yawValid = std::isfinite(input.yawEnuRad) && row["yawValid"].as<bool>();
    input.navigationValid = row["navigationValid"].as<bool>();
    input.sensorsReady = row["sensorsReady"].as<bool>();
    input.landingInputsReady = row["landingInputsReady"].as<bool>();
    input.sending = row["sending"].as<bool>();
    input.alignmentValid = row["alignmentValid"].as<bool>();
    input.fault = row["fault"].as<std::string>("");
    return input;
}

YAML::Node readPacket(const std::string& line, const NadirCamera& camera) {
    const auto packet = YAML::Load(line);
    auto row = packet["tick"] ? packet["tick"] : packet;
    if (packet["tick"]) {
        if (row["detections"] || !packet["detections"].IsSequence()) {
            throw std::invalid_argument("ambiguous vision packet");
        }
        if ((row["imagePath"] || packet["detections"].size() != 0) &&
            (packet["width"].as<int>() != camera.width || packet["height"].as<int>() != camera.height)) {
            throw std::invalid_argument("image size differs from simulated_nadir calibration");
        }
        row["detections"] = packet["detections"];
    }
    return row;
}

void writeOutput(const TagTaskInput& input, const TagTaskOutput& output) {
    std::cout << std::setprecision(17) << "{\"timeNs\":" << input.now.nanoseconds()
              << ",\"state\":\"" << toString(output.state) << "\",\"phase\":\"" << toString(output.phase)
              << "\",\"reason\":\"" << jsonEscape(output.reason) << "\",\"fix\":"
              << (input.tagFix ? "true" : "false") << ",\"actions\":[";
    bool first = true;
    for (const auto action : output.actions) {
        std::cout << (first ? "\"" : ",\"") << toString(action) << "\"";
        first = false;
    }
    std::cout << "]";
    if (output.reference.header.valid) {
        const auto& p = output.reference.targetPositionEnuM;
        const auto& v = output.reference.targetVelocityEnuMps;
        std::cout << ",\"target\":[" << p.x() << ',' << p.y() << ',' << p.z()
                  << "],\"velocity\":[" << v.x() << ',' << v.y() << ',' << v.z()
                  << "],\"yaw\":" << output.reference.yawEnuRad;
    }
    std::cout << "}" << std::endl;
}

}  // namespace

int runTagReplay(const std::string& mission, const std::string& calibration) {
    const auto camera = readCamera(calibration);
    TagTaskRuntimeConfig config;
    config.velocityMode = true;
    config.expectedBoardIdentity = "tag36h11:" + std::to_string(camera.tagId);
    TagFlightTask task(loadMissionDefinition(mission), config);
    std::optional<RuntimeTime> last;
    std::uint64_t epoch = 0;
    for (std::string line; std::getline(std::cin, line);) {
        auto row = readPacket(line, camera);
        auto input = readInput(row);
        const auto frameEpoch = row["epoch"].as<std::uint64_t>();
        if (!last) {
            epoch = frameEpoch;
            if (!task.start(input.now, input.sessionId)) {
                throw std::invalid_argument("cannot start tag task");
            }
        } else if (input.now <= *last || frameEpoch != epoch) {
            throw std::invalid_argument("non-monotonic tick or clock epoch changed");
        }
        last = input.now;
        input.tagFix = pairedFix(row, input, camera, seconds(task.config().tag.timeoutS));
        const auto output = task.update(input);
        writeOutput(input, output);
        if (output.state == TagTaskState::Complete || output.state == TagTaskState::FaultLatched) {
            return output.state == TagTaskState::Complete ? 0 : 1;
        }
    }
    return last ? 3 : 2;
}

int runTagStream(const CommonOptions& options, config::ApplicationConfig config) {
    const auto camera = readCamera(options.tagCamera);
    const auto mission = loadMissionDefinition(config.missionFile);
    if (!mission.task || mission.route) {
        throw std::invalid_argument("--tag-camera requires a tag_landing task");
    }
    const auto layout = resolveOutputLayout(options, config);
    std::filesystem::create_directories(layout.outputDirectory);
    config.logging.directory = layout.logDirectory;
    TagTaskRuntimeConfig timing;
    timing.velocityMode = true;
    timing.prestreamS = std::max(timing.prestreamS, config.output.minPrestream.count() * 1e-9);
    timing.expectedBoardIdentity = "tag36h11:" + std::to_string(camera.tagId);

    auto sink = std::make_shared<RecordingCommandSink>();
    std::shared_ptr<ReplayClock> clock;
    std::unique_ptr<FlightRuntime> runtime;
    std::uint64_t sequence = 0;
    int result = 3;
    for (std::string line; std::getline(std::cin, line);) {
        const auto row = readPacket(line, camera);
        auto input = readInput(row);
        const auto epoch = row["epoch"].as<std::uint64_t>();
        if (input.sessionId == 0 || epoch == 0) {
            throw std::invalid_argument("missing session or epoch");
        }
        if (!runtime) {
            clock = std::make_shared<ReplayClock>(input.now, epoch);
            FlightRuntimeOptions setup;
            setup.config = config;
            setup.mode = config::ApplicationMode::Replay;
            setup.manualMode = true;
            setup.clock = clock;
            setup.sink = sink;
            setup.missionSource = std::make_unique<ConfigMissionSource>(mission);
            setup.tagReplay = timing;
            setup.logFileName = layout.logFileName;
            runtime = std::make_unique<FlightRuntime>(std::move(setup));
            const auto status = runtime->initialize();
            if (!status.isOk()) {
                throw std::runtime_error(status.message());
            }
            const auto started = runtime->start();
            if (!started.isOk()) {
                throw std::runtime_error(started.message());
            }
        } else {
            if (input.now <= clock->now() || epoch != clock->epoch()) {
                throw std::invalid_argument("non-monotonic tick or clock epoch changed");
            }
            clock->advanceTo(input.now);
        }
        input.tagFix = pairedFix(row, input, camera, seconds(mission.task->tag.timeoutS));
        const auto attitude = rotationFromYaw(input.yawEnuRad);
        VehicleTelemetry telemetry;
        telemetry.header = {readTime(row["statusTimeNs"]), input.now, input.now, ++sequence, 1, epoch, 0, true};
        telemetry.attitudeBodyFluToWorldEnu = attitude;
        telemetry.linkConnected = input.connected;
        telemetry.armed = input.armed;
        telemetry.offboard = input.modeDetail == "offboard";
        telemetry.landedKnown = input.landedKnown;
        telemetry.landed = input.landed == TagLandedState::Ground;
        telemetry.px4RestartEpoch = input.bootEpoch;
        NavigationState nav;
        nav.header = {readTime(row["poseTimeNs"]), input.now, input.now, sequence, 2, epoch, 0,
                      input.navigationValid && input.yawValid};
        nav.positionEnuM = input.positionEnuM;
        nav.velocityEnuMps = input.velocityEnuMps;
        nav.attitudeBodyFluToWorldEnu = attitude;
        nav.yawEnuRad = input.yawEnuRad;
        if (!runtime->submitTelemetry(telemetry) || !runtime->submitNavigation(nav)) {
            throw std::runtime_error("tag input queue rejected tick");
        }
        const auto output = runtime->pollTagReplay(input);
        writeOutput(input, output);
        const auto status = runtime->missionStatus();
        if (runtime->sessionTerminal() || status.state == MissionState::Failed ||
            output.state == TagTaskState::Complete || output.state == TagTaskState::FaultLatched) {
            result = runtime->flightState() == FlightState::Complete && status.state == MissionState::Completed &&
                             output.state == TagTaskState::Complete ? 0 : 1;
            break;
        }
    }
    if (!runtime) {
        throw std::invalid_argument("no tag input");
    }
    CommandTrace trace(std::filesystem::path(layout.outputDirectory) / "commands.jsonl", sink->name());
    for (const auto& command : sink->commands()) {
        trace.append(command);
    }
    if (!trace.finish() || sink->droppedCount() != 0) {
        throw std::runtime_error("incomplete tag command recording");
    }
    const auto status = runtime->missionStatus();
    std::cerr << "tag replay: session=" << toString(runtime->flightState()) << " mission=" << toString(status.state)
              << " reason=" << status.reason << " ticks=" << sequence << " sink=" << sink->name()
              << " commands=" << sink->sentCount() << " error=" << runtime->lastError() << '\n';
    runtime->stop();
    return result;
}

}  // namespace boomBirds::app::offline
