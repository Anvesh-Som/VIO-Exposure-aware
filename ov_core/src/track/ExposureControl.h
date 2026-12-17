// Exposure processing modes and scalar observation noise. GPL-3.0-or-later.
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
  enum class Mode { Full, Baseline, Isotropic };

  static const char *name(Mode mode) {
    return mode == Mode::Baseline ? "baseline" : mode == Mode::Isotropic ? "isotropic" : "full";
  }

  static Mode mode() {
    static const Mode selected = [] {
      const char *value = std::getenv("OV_EXPOSURE_CONTROL");
      const std::string text = value ? value : "full";
      Mode result;
      if (text == "full") result = Mode::Full;
      else if (text == "baseline") result = Mode::Baseline;
      else if (text == "isotropic") result = Mode::Isotropic;
      else throw std::invalid_argument("OV_EXPOSURE_CONTROL must be full, baseline, or isotropic");
      std::cerr << "[EXPOSURE CONTROL] mode=" << name(result)
                << "; patch fitting=" << (result == Mode::Full ? "enabled" : "disabled") << '\n';
      return result;
    }();
    return selected;
  }

  // Variance is clipped to [4, 25] pixels squared for predicted smear >= 0.75 px.
  // A zero matrix selects the updater's configured observation noise.
  static Eigen::Matrix2d fallback_covariance(Mode mode, double blur) {
    if (mode == Mode::Baseline || !(blur >= 0.75)) return Eigen::Matrix2d::Zero();
    const double variance = std::min(25.0, std::max(4.0, 0.25 * blur * blur));
    return variance * Eigen::Matrix2d::Identity();
  }
};
} // namespace ov_core
#endif
