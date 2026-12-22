// One mono camera plus body FLU IMU. Wire format is little-endian on the WSL host.
#include "core/VioManager.h"
#include "state/State.h"
#include "utils/print.h"
#include "utils/sensor_data.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

static void readExact(void *target, size_t size) {
  if (!std::cin.read(static_cast<char *>(target), size))
    throw std::runtime_error("incomplete VIO packet");
}

int main(int argc, char **argv) try {
  // OpenVINS writes diagnostics to stdout. Reserve the original pipe for replies.
  const int descriptor = dup(STDOUT_FILENO);
  if (descriptor < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0)
    throw std::runtime_error("failed to isolate estimator output");
  auto *out = fdopen(descriptor, "w");
  if (!out || argc != 2)
    throw std::invalid_argument("expected estimator_config.yaml and stdout pipe");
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
  std::fputs("ready\n", out);
  std::fflush(out);

  constexpr double origin = 100.;
  constexpr double timeout = 0.5;
  while (std::cin.peek() != EOF) {
    double stamp;
    uint32_t count, pixels;
    readExact(&stamp, sizeof(stamp));
    readExact(&count, sizeof(count));
    readExact(&pixels, sizeof(pixels));
    if (!std::isfinite(stamp) || count > 30000 || (pixels && pixels != 640 * 480))
      throw std::invalid_argument("invalid packet header");
    for (uint32_t i = 0; i < count; i++) {
      double input[7];
      readExact(input, sizeof(input));
      ov_core::ImuData sample;
      sample.timestamp = input[0] + origin;
      sample.wm = Eigen::Vector3d(input[1], input[2], input[3]);
      sample.am = Eigen::Vector3d(input[4], input[5], input[6]);
      estimator.feed_measurement_imu(sample);
    }
    const double now = stamp + origin;
    if (pixels) {
      cv::Mat image(480, 640, CV_8UC1);
      readExact(image.data, pixels);
      ov_core::CameraData frame;
      frame.timestamp = now;
      frame.sensor_ids = {0};
      frame.images = {image};
      frame.masks.push_back(cv::Mat::zeros(image.size(), CV_8UC1));
      estimator.feed_measurement_camera(frame);
    }
    const auto &updates = estimator.visual_updates();
    auto state = estimator.get_state();
    const bool initialized = estimator.state_initialized();
    const bool current = pixels && initialized && std::abs(state->_timestamp - now) <= 1e-6;
    const bool fresh = current && updates.fresh(now, timeout);
    const double age = updates.count() ? now - updates.timestamp() : -1.;
    std::fprintf(out, "%.17g %d %d %d %d %zu %zu %.17g", stamp, initialized, current, fresh,
                 current && estimator.zero_velocity_update_active(), updates.count(), updates.features(), age);
    if (current) {
      const auto p = state->_imu->pos();
      const auto q = state->_imu->quat();
      const auto v = state->_imu->vel();
      if (!p.allFinite() || !q.allFinite() || !v.allFinite() || std::abs(q.norm() - 1.) > 1e-4)
        throw std::runtime_error("invalid estimator state");
      double yaw = std::atan2(2 * (q(3)*q(2) + q(0)*q(1)),
                              1 - 2 * (q(1)*q(1) + q(2)*q(2))) * (180. / std::acos(-1.));
      for (double value : {p.x(), p.y(), p.z(), q(0), q(1), q(2), q(3), yaw, v.x(), v.y(), v.z()})
        std::fprintf(out, " %.17g", value);
    }
    std::fputc('\n', out);
    if (std::fflush(out) != 0)
      throw std::runtime_error("VIO peer closed");
  }
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
