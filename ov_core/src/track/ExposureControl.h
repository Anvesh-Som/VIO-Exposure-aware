// First controlled experiment for the exposure MVP. GPL-3.0-or-later.
#ifndef OV_CORE_EXPOSURE_CONTROL_H
#define OV_CORE_EXPOSURE_CONTROL_H
#include <Eigen/Core>
#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace ov_core {
class ExposureControl {
public:
  // Gyro: KLT starts at the gyro-predicted pixel. Cross: Gyro + blur-to-blur matching. Both keep the configured R.
  enum class Mode { Full, Baseline, Isotropic, Gyro, Cross };

  static const char *name(Mode mode) {
    return mode == Mode::Baseline ? "baseline" : mode == Mode::Isotropic ? "isotropic" : mode == Mode::Gyro ? "gyro" : mode == Mode::Cross ? "cross" : "full";
  }

  static Mode mode() {
    static const Mode selected = [] {
      const char *value = std::getenv("OV_EXPOSURE_CONTROL");
      const std::string text = value ? value : "full";
      Mode result;
      if (text == "full") result = Mode::Full;
      else if (text == "baseline") result = Mode::Baseline;
      else if (text == "isotropic") result = Mode::Isotropic;
      else if (text == "gyro") result = Mode::Gyro;
      else if (text == "cross") result = Mode::Cross;
      else throw std::invalid_argument("OV_EXPOSURE_CONTROL must be full, baseline, isotropic, gyro or cross");
      std::cerr << "[EXPOSURE CONTROL] mode=" << name(result)
                << "; patch fitting=" << (result == Mode::Full ? "enabled" : "disabled") << '\n';
      return result;
    }();
    return selected;
  }

  // This is the EXISTING fallback rule, not a newly calibrated noise model.
  // Zero is the feature database sentinel for the configured baseline R.
  static Eigen::Matrix2d fallback_covariance(Mode mode, double blur) {
    if (mode == Mode::Baseline || mode == Mode::Gyro || mode == Mode::Cross || !(blur >= 0.75)) return Eigen::Matrix2d::Zero();
    const double variance = std::min(25.0, std::max(4.0, 0.25 * blur * blur));
    return variance * Eigen::Matrix2d::Identity();
  }
};
} // namespace ov_core
#endif
