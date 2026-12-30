#pragma once

#include <filesystem>
#include <fstream>
#include <ostream>
#include <string>

#include "application/CommandLine.hpp"

#include "runtime/FlightRuntime/FlightRuntime.hpp"

namespace boomBirds::app {

/// 仿真和回放使用相同的指令格式。只记发送成功的指令，不把输出或仿真真值写入传感器回放。
class CommandTrace {
public:
    CommandTrace(const std::filesystem::path& path, const std::string& sinkName)
        : output_(path, std::ios::binary | std::ios::trunc), sink_(jsonEscape(sinkName)) {}

    void append(const VelocityCommand& command) {
        output_ << "{\"sequence\":" << command.header.sequence
                << ",\"time\":" << formatJsonDouble(command.header.sampleTime.seconds())
                << ",\"purpose\":\"" << toString(command.purpose) << "\""
                << ",\"velocity\":" << formatJsonVector3(command.velocityEnuMps)
                << ",\"yaw\":" << formatJsonDouble(command.yawEnuRad)
                << ",\"sessionId\":" << command.header.sessionId
                << ",\"sink\":\"" << sink_ << "\""
                << ",\"timeNs\":" << command.header.sampleTime.nanoseconds()
                << ",\"yawRate\":" << formatJsonDouble(command.yawRateRadps) << "}\n";
    }

    [[nodiscard]] bool finish() {
        output_.close();
        return !output_.fail();
    }

private:
    std::ofstream output_;
    std::string sink_;
};

inline void writeRuntimeCounters(std::ostream& out, const RuntimeCounters& counters) {
    out << "{\"inputEvents\": " << counters.inputEvents
        << ", \"inputDropped\": " << counters.inputDropped
        << ", \"rejectedEpochInputs\": " << counters.rejectedEpochInputs
        << ", \"rejectedOutOfOrderTmf\": " << counters.rejectedOutOfOrderTmf
        << ", \"malformedTmfFrames\": " << counters.malformedTmfFrames
        << ", \"invalidVelocityCommands\": " << counters.invalidVelocityCommands
        << ", \"velocityFeedbackMismatches\": " << counters.velocityFeedbackMismatches
        << ", \"velocityFeedbackUnavailable\": " << counters.velocityFeedbackUnavailable
        << ", \"controlCycles\": " << counters.controlCycles
        << ", \"outputFaults\": " << counters.outputFaults
        << ", \"obstacleMapUpdates\": " << counters.obstacleMapUpdates
        << ", \"detourRequests\": " << counters.detourRequests
        << ", \"detourPlans\": " << counters.detourPlans
        << ", \"detourWaypointsReached\": " << counters.detourWaypointsReached
        << ", \"obstacleProjectionErrors\": " << counters.obstacleProjectionErrors
        << ", \"avoidanceStops\": " << counters.avoidanceStops
        << ", \"avoidanceLatched\": " << counters.avoidanceLatched
        << ", \"missionCommands\": " << counters.missionCommands << "}";
}

}  // namespace boomBirds::app
