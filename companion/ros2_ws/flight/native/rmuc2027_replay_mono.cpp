// Single-process front-mono replay. Input rows carry only IMU or image observations.
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/print.h"
#include "utils/sensor_data.h"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>

int main(int argc, char **argv) try {
  const bool resetOnStale = argc == 5 && std::string(argv[4]) == "--reset-on-stale";
  if (argc != 4 && !resetOnStale)
    throw std::invalid_argument("expected estimator_config.yaml, states.csv, diagnostics.jsonl [--reset-on-stale]");
  auto parser = std::make_shared<ov_core::YamlParser>(argv[1]);
  ov_core::Printer::setPrintLevel("WARNING");
  ov_msckf::VioManagerOptions options;
  options.print_and_load(parser);
  if (!parser->successful() || options.use_stereo || options.state_options.num_cameras != 1)
    throw std::invalid_argument("expected one calibrated monocular camera");
  options.use_multi_threading_subs = false;
  options.use_multi_threading_pubs = false;
  options.num_opencv_threads = 1;
  ov_msckf::VioManager estimator(options);
  estimator.enable_camera_diagnostics(true);
  std::ofstream output(argv[2]), diagnostics(argv[3]);
  output.exceptions(std::ios::badbit | std::ios::failbit);
  diagnostics.exceptions(std::ios::badbit | std::ios::failbit);
  output << std::setprecision(15)
         << "t,initialized,zupt,updates,features,age,fresh,x,y,z,qx,qy,qz,qw,yaw,vx,vy,vz\n";

  // Avoid t=0 as a sentinel in the estimator. All exported times stay relative to the input.
  constexpr double timeOrigin = 100.;
  constexpr double visualTimeout = 0.5;
  bool hadVisualPose = false;
  char kind;
  while (std::cin >> kind) {
    double stamp;
    if (!(std::cin >> stamp))
      throw std::runtime_error("missing timestamp");
    if (kind == 'I') {
      ov_core::ImuData sample;
      sample.timestamp = stamp + timeOrigin;
      if (!(std::cin >> sample.wm.x() >> sample.wm.y() >> sample.wm.z()
                     >> sample.am.x() >> sample.am.y() >> sample.am.z()))
        throw std::runtime_error("invalid IMU");
      estimator.feed_measurement_imu(sample);
      continue;
    }
    if (kind != 'C')
      throw std::runtime_error("expected I or C");
    std::string path;
    std::getline(std::cin >> std::ws, path);
    cv::Mat image = cv::imread(path, cv::IMREAD_UNCHANGED);
    if (image.size() != cv::Size(640, 480) || image.type() != CV_8UC1)
      throw std::runtime_error("expected 640x480 mono8: " + path);
    ov_core::CameraData frame;
    frame.timestamp = stamp + timeOrigin;
    frame.sensor_ids = {0};
    frame.images = {image};
    frame.masks.push_back(cv::Mat::zeros(image.size(), CV_8UC1));
    estimator.feed_measurement_camera(frame);
    diagnostics << estimator.camera_diagnostics_json() << '\n';
    const auto &updates = estimator.visual_updates();
    auto state = estimator.get_state();
    bool initialized = estimator.state_initialized();
    bool current = initialized && std::abs(state->_timestamp - frame.timestamp) <= 1e-6;
    bool fresh = current && updates.fresh(frame.timestamp, visualTimeout);
    double age = updates.count() ? frame.timestamp - updates.timestamp() : -1.;
    output << stamp << ',' << initialized << ',' << estimator.zero_velocity_update_active()
           << ',' << updates.count() << ',' << updates.features() << ',' << age << ',' << fresh;
    const bool expired = resetOnStale && hadVisualPose && age > visualTimeout;
    hadVisualPose |= fresh;
    if (!current) {
      output << ",,,,,,,,,,,\n";
      if (expired)
        break;
      continue;
    }
    // Same quaternion component order as the OpenVINS ROS poseimu output.
    const auto p = state->_imu->pos();
    const auto q = state->_imu->quat();
    const auto v = state->_imu->vel();
    if (!p.allFinite() || !q.allFinite() || !v.allFinite() || std::abs(q.norm() - 1.) > 1e-4)
      throw std::runtime_error("invalid filter state");
    double yaw = std::atan2(2 * (q(3)*q(2) + q(0)*q(1)),
                            1 - 2 * (q(1)*q(1) + q(2)*q(2))) * (180. / std::acos(-1.));
    output << ',' << p.x() << ',' << p.y() << ',' << p.z()
           << ',' << q(0) << ',' << q(1) << ',' << q(2) << ',' << q(3)
           << ',' << yaw << ',' << v.x() << ',' << v.y() << ',' << v.z() << '\n';
    if (expired)
      break;
  }
  output.close();
  diagnostics.close();
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
