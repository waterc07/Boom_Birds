#pragma once

#include "application/CommandLine.hpp"
#include "mission/tasks/TagObservation.hpp"

namespace boomBirds::app::offline {

NadirCamera readCamera(const std::string& path);
int runTagReplay(const std::string& mission, const std::string& calibration);
int runTagStream(const CommonOptions& options, config::ApplicationConfig config);

}  // namespace boomBirds::app::offline
