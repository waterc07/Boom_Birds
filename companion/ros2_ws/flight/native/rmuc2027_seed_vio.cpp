// Front mono and FLU IMU, with optional navigator initialization on a fresh process.
#include "core/VioManager.h"
#include "state/State.h"
#ifdef BB_REALTIME_TRACKS
#include "state/StateHelper.h"
#include "track/TrackBase.h"
#endif
#include "utils/print.h"
#include "utils/sensor_data.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <stdexcept>
#include <unistd.h>

#ifdef BB_REALTIME_TRACKS
// KLT observations are available before triangulation and while the filter initializes.
class TrackedEstimator final : public ov_msckf::VioManager {
public:
  using ov_msckf::VioManager::VioManager;

  void writeTracks(FILE *out) const {
    const auto points = trackFEATS->get_last_obs();
    const auto ids = trackFEATS->get_last_ids();
    const auto &uv = points.at(0);
    const auto &features = ids.at(0);
    if (uv.size() != features.size())
      throw std::runtime_error("inconsistent OpenVINS observations");
    const float scale = params.downsample_cameras ? 2.f : 1.f;
    for (size_t i = 0; i < features.size(); ++i) {
      const cv::Point2f pt = uv[i].pt * scale;
      if (pt.x >= 0 && pt.x < 640 && pt.y >= 0 && pt.y < 480)
        std::fprintf(out, " %zu %.9g %.9g", features[i], pt.x, pt.y);
    }
  }
};
#else
using TrackedEstimator = ov_msckf::VioManager;
#endif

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
  TrackedEstimator estimator(options);
  std::fputs("ready\n", out);
  std::fflush(out);

  constexpr double origin = 100.;
  constexpr double timeout = 0.5;
  bool firstPacket = true;
  bool pending = false;
  bool seeded = false;
  size_t previousUpdates = 0;
  while (std::cin.peek() != EOF) {
    double stamp;
    uint32_t count, pixels;
    readExact(&stamp, sizeof(stamp));
    readExact(&count, sizeof(count));
    readExact(&pixels, sizeof(pixels));
    if (!std::isfinite(stamp) || count > 30000 || (pixels && pixels != 640 * 480))
      throw std::invalid_argument("invalid packet header");
    if (firstPacket && count == 0 && pixels == 0) {
      // The public loader takes [time, q_xyzw, p, v, bg, ba]. Only q and v come
      // from the navigator. Local position and IMU biases start at zero.
      double input[7];
      readExact(input, sizeof(input));
      Eigen::Matrix<double, 17, 1> seed = Eigen::Matrix<double, 17, 1>::Zero();
      seed(0) = stamp + origin;
      seed.segment<4>(1) = Eigen::Map<const Eigen::Vector4d>(input);
      seed.segment<3>(8) = Eigen::Map<const Eigen::Vector3d>(input + 4);
      if (!seed.allFinite() || std::abs(seed.segment<4>(1).norm()-1.) > 1e-6)
        throw std::invalid_argument("invalid navigator estimate");
      estimator.initialize_with_gt(seed);
#ifdef BB_REALTIME_TRACKS
      // Match rmuc2027_realtime_vio.cpp when replacing the realtime flight helper.
      // Error-state order: attitude, position, velocity, gyro bias, accelerometer bias.
      auto state = estimator.get_state();
      if (state->_imu->size() != 15)
        throw std::runtime_error("expected a 15-dimensional IMU error state");
      constexpr double sigma[] = {.006, .050, .040, .001, .015};
      Eigen::MatrixXd cov = Eigen::MatrixXd::Zero(15, 15);
      for (int i = 0; i < 15; ++i)
        cov(i, i) = sigma[i / 3] * sigma[i / 3];
      const std::vector<std::shared_ptr<ov_type::Type>> order{state->_imu};
      ov_msckf::StateHelper::set_initial_covariance(state, cov, order);
      if (!ov_msckf::StateHelper::get_marginal_covariance(state, order).isApprox(cov))
        throw std::runtime_error("seed covariance verification failed");
#endif
      firstPacket = false;
      pending = seeded = true;
      continue;
    }
    firstPacket = false;
    if (!count || (pending && (stamp + origin != estimator.get_state()->_timestamp || count != 1 || pixels)))
      throw std::invalid_argument("seed requires one boundary IMU sample");
    for (uint32_t i = 0; i < count; i++) {
      double input[7];
      readExact(input, sizeof(input));
      ov_core::ImuData sample;
      sample.timestamp = input[0] + origin;
      sample.wm = Eigen::Vector3d(input[1], input[2], input[3]);
      sample.am = Eigen::Vector3d(input[4], input[5], input[6]);
      if (pending && sample.timestamp != stamp + origin)
        throw std::invalid_argument("initial IMU timestamp mismatch");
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
    const bool current = (pixels || pending) && initialized && std::abs(state->_timestamp - now) <= 1e-6;
    const bool fresh = current && !pending && updates.fresh(now, timeout) &&
                       (!seeded || updates.count() > previousUpdates);
    previousUpdates = updates.count();
    pending = false;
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
#ifdef BB_REALTIME_TRACKS
    std::fputs("\ttracks", out);
    if (pixels)
      estimator.writeTracks(out);
#endif
    std::fputc('\n', out);
    if (std::fflush(out) != 0)
      throw std::runtime_error("VIO peer closed");
  }
  return 0;
} catch (const std::exception &error) {
  std::cerr << error.what() << '\n';
  return 1;
}
