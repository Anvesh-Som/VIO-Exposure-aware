// Deterministic offline runner without ROS: same feeding order as the serial ROS 2 path.
// usage: run_offline_msckf <converted sequence dir> <raw dir containing left_images/> <state.txt> [first image index]
// The exposure mode is OV_EXPOSURE_CONTROL (full | baseline | isotropic). Exposure processing starts after the first filter
// update, so every mode gets a bit-identical initial state. Set OV_EXPOSURE_FROM_START=1 to activate it from the first image.
// Compile with -DSTOCK_OPENVINS inside an unmodified upstream checkout (no exposure fields in CameraData).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/opencv.hpp>

#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "state/State.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "utils/quat_ops.h"

int main(int argc, char **argv) {
  const std::string converted = argv[1], raw = argv[2], out_path = argv[3];
  const size_t first = argc > 4 ? std::stoul(argv[4]) : 0;

  auto parser = std::make_shared<ov_core::YamlParser>(converted + "/config/estimator_config.yaml");
  ov_core::Printer::setPrintLevel("INFO");
  ov_msckf::VioManagerOptions params;
  params.print_and_load(parser);
  // Everything that depends on wall-clock time or thread scheduling is switched off.
  params.use_multi_threading_subs = false;
  params.use_multi_threading_pubs = false;
  params.num_opencv_threads = 1;
  params.init_options.init_dyn_mle_max_threads = 1;
  params.init_options.init_dyn_mle_max_time = 1e3;
  params.record_timing_information = false;
  auto app = std::make_shared<ov_msckf::VioManager>(params);

  // fractional microseconds in the raw files -> integer ns, one line per image, '#' header
  auto read_ns = [&](const std::string &file) {
    std::ifstream in(raw + "/left_images/" + file);
    std::vector<long long> ns;
    for (std::string l; std::getline(in, l);)
      if (l[0] != '#')
        ns.push_back(std::llround(std::stod(l) * 1000.0));
    return ns;
  };
  const std::vector<long long> stamps = read_ns("image_timestamps_left.txt"), exposures = read_ns("image_exposures_left.txt");

  std::string line;
  std::vector<ov_core::ImuData> imu;
  std::ifstream imu_file(raw + "/imu_data.txt");
  while (std::getline(imu_file, line)) {
    double t, w[3], a[3];
    if (line[0] == '#' || std::sscanf(line.c_str(), "%lf %lf %lf %lf %lf %lf %lf", &t, w, w + 1, w + 2, a, a + 1, a + 2) != 7)
      continue;
    ov_core::ImuData m;
    const long long ns = std::llround(t * 1000.0);
    m.timestamp = ns / 1000000000LL + (ns % 1000000000LL) * 1e-9; // as in the ROS callback
    m.wm << w[0], w[1], w[2];
    m.am << a[0], a[1], a[2];
    imu.push_back(m);
  }
  printf("[offline]: %zu images, %zu imu, first image %zu\n", stamps.size(), imu.size(), first);

  FILE *out = fopen(out_path.c_str(), "w");
  const bool from_start = std::getenv("OV_EXPOSURE_FROM_START") != nullptr;
  std::deque<ov_core::ImuData> buffer;
  double last_saved = -1;
  size_t k = first;
  while (stamps[k] * 1e-9 - 0.5e-9 * exposures[k] < imu.front().timestamp)
    ++k; // image without IMU coverage (image 0 of some sequences)
  for (const auto &m : imu) {
    buffer.push_back(m);
    while (buffer.size() > 2 && buffer[1].timestamp < m.timestamp - 1.0)
      buffer.pop_front();
    app->feed_measurement_imu(m);

    const double offset = app->get_state()->_calib_dt_CAMtoIMU->value()(0);
    for (; k < stamps.size(); ++k) {
      const double t = stamps[k] / 1000000000LL + (stamps[k] % 1000000000LL) * 1e-9;
      const double exposure = exposures[k] * 1e-9;
      if (t + 0.5 * exposure >= m.timestamp - offset)
        break;
      char name[32];
      std::snprintf(name, sizeof(name), "/%05zu.jpg", k);
      ov_core::CameraData cam;
      cam.timestamp = t;
      cam.sensor_ids.push_back(0);
      cam.images.push_back(cv::imread(raw + "/left_images" + name, cv::IMREAD_GRAYSCALE));
      cam.masks.push_back(params.use_mask ? params.masks.at(0) : cv::Mat::zeros(cam.images[0].size(), CV_8UC1));
      if (params.use_stereo) { // same index, time and exposure as the left image
        cam.sensor_ids.push_back(1);
        cam.images.push_back(cv::imread(raw + "/right_images" + name, cv::IMREAD_GRAYSCALE));
        cam.masks.push_back(cam.masks[0].clone());
      }
#ifndef STOCK_OPENVINS
      if (from_start || app->initialized()) {
        cam.exposure_seconds = exposure;
        cam.exposure_imu.assign(buffer.begin(), buffer.end());
        cam.cam_to_imu_offset = offset;
        cam.gyro_bias = app->get_state()->_imu->bias_g();
        cam.R_ItoC = app->get_state()->_calib_IMUtoCAM.at(0)->Rot();
        if (params.use_stereo) {
          const auto left = app->get_state()->_calib_IMUtoCAM.at(0), right = app->get_state()->_calib_IMUtoCAM.at(1);
          cam.R_ItoC_right = right->Rot();
          if (std::getenv("OV_STEREO_CHECK")) { // E = [t]x R with x_right = R x_left + t
            const Eigen::Matrix3d R = right->Rot() * left->Rot().transpose();
            const Eigen::Matrix3d E = ov_core::skew_x(right->pos() - R * left->pos()) * R;
            for (int i = 0; i < 9; ++i)
              cam.E_LtoR(i / 3, i % 3) = E(i / 3, i % 3);
          }
        }
      }
#endif
      app->feed_measurement_camera(cam);
      const auto state = app->get_state();
      if (!app->initialized() || state->_timestamp == last_saved)
        continue;
      last_saved = state->_timestamp;
      // same leading columns as the ROS state file: t (camera clock), q_GtoI (JPL xyzw), p, v, bg, ba; then the camera-IMU time offset
      fprintf(out, "%.5f", state->_timestamp);
      const Eigen::VectorXd x = state->_imu->value();
      for (int i = 0; i < 16; ++i)
        fprintf(out, " %.9f", x(i));
      fprintf(out, " %.7f\n", state->_calib_dt_CAMtoIMU->value()(0));
    }
  }
  fclose(out);
  return 0;
}
