// First controlled experiment for the exposure MVP. GPL-3.0-or-later.
#ifndef OV_CORE_EXPOSURE_CONTROL_H
#define OV_CORE_EXPOSURE_CONTROL_H
#include <Eigen/Core>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <stdexcept>
#include <string>

namespace ov_core {
class ExposureControl {
public:
  // Gyro: KLT starts at the gyro-predicted pixel. Cross: Gyro + blur-to-blur matching. Both keep the configured R.
  // GyroIso: Gyro with the scalar R rule of Isotropic.
  // Coord: the reference-patch refinement of Full, with the configured R for every observation (refined or not).
  // Relink: baseline KLT; points it loses are searched again in the same frame (TrackKLT::relink), configured R.
  // Hses: risk-adaptive KLT front end of HS-ES-VINS (Sensors 2026, 26(18), 5849), configured R. HsesIso: with the scalar R rule.
  enum class Mode { Full, Baseline, Isotropic, Gyro, Cross, GyroIso, Coord, Relink, Hses, HsesIso };

  static const char *name(Mode mode) {
    return mode == Mode::Baseline ? "baseline" : mode == Mode::Isotropic ? "isotropic" : mode == Mode::Gyro ? "gyro" : mode == Mode::Cross ? "cross" : mode == Mode::GyroIso ? "gyroiso" : mode == Mode::Coord ? "coord" : mode == Mode::Relink ? "relink" : mode == Mode::Hses ? "hses" : mode == Mode::HsesIso ? "hsesiso" : "full";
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
      else if (text == "gyroiso") result = Mode::GyroIso;
      else if (text == "coord") result = Mode::Coord;
      else if (text == "relink") result = Mode::Relink;
      else if (text == "hses") result = Mode::Hses;
      else if (text == "hsesiso") result = Mode::HsesIso;
      else throw std::invalid_argument("OV_EXPOSURE_CONTROL must be full, baseline, isotropic, gyro, cross, gyroiso, coord, relink, hses or hsesiso");
      std::cerr << "[EXPOSURE CONTROL] mode=" << name(result)
                << "; patch fitting=" << (result == Mode::Full || result == Mode::Coord ? "enabled" : "disabled") << '\n';
      return result;
    }();
    return selected;
  }

  // This is the EXISTING fallback rule, not a newly calibrated noise model.
  // Zero is the feature database sentinel for the configured baseline R.
  static Eigen::Matrix2d fallback_covariance(Mode mode, double blur) {
    // OV_EXPOSURE_NOISE="s0,a" (with baseline, gyro or cross): R = (s0^2 + (a * streak)^2) I for every observation
    static const Eigen::Vector2d noise = [] {
      Eigen::Vector2d v(0, 0);
      if (const char *text = std::getenv("OV_EXPOSURE_NOISE"))
        std::sscanf(text, "%lf,%lf", &v(0), &v(1));
      return v;
    }();
    if (noise(0) > 0.0 && blur >= 0.0)
      return (noise(0) * noise(0) + noise(1) * noise(1) * blur * blur) * Eigen::Matrix2d::Identity();
    if (mode == Mode::Baseline || mode == Mode::Gyro || mode == Mode::Cross || mode == Mode::Coord || mode == Mode::Relink || mode == Mode::Hses || !(blur >= 0.75)) return Eigen::Matrix2d::Zero();
    const double variance = std::min(25.0, std::max(4.0, 0.25 * blur * blur));
    return variance * Eigen::Matrix2d::Identity();
  }
};
} // namespace ov_core
#endif
