#ifndef OV_CORE_EXPOSURE_PATCH_H
#define OV_CORE_EXPOSURE_PATCH_H

#include <Eigen/Eigen>
#include <opencv2/core.hpp>
#include <vector>

#include "utils/sensor_data.h"

namespace ov_core {
class CamBase;

/// Rotation-only, finite-exposure patch matching. Coordinates and covariance are in raw pixels.
class ExposurePatch {
public:
  struct Reference {
    cv::Mat1f pixels; // 41 x 41, centered on the reference observation
    cv::Point2f point;
    double time = 0.0;
  };

  // Optional diagnostics only. These are pixel measurement covariances, not
  // the filter's pose/state covariance. Empty images mean no valid model.
  struct Diagnostics {
    const char *reason = "not_attempted";
    int iterations = 0;
    cv::Point2f evaluated_point;
    double cost_before = -1.0, cost_after = -1.0;
    Eigen::Matrix2d raw_covariance = Eigen::Matrix2d::Zero();
    cv::Mat1f predicted_before, observed_before, predicted_after, observed_after;
  };

  static bool rotation_between(const CameraData &data, double from, double to, Eigen::Matrix3d &rotation);
  static double streak_pixels(const CameraData &data, CamBase &camera, const cv::Point2f &point, double time,
                              double duration);
  /// Pixel of a point seen at time `from` after pure camera rotation until time `to`.
  static cv::Point2f rotate_pixel(const CameraData &data, CamBase &camera, const cv::Point2f &point, double from, double to);
  /// Displacement of a point relative to the exposure midpoint `time`, at 9 uniform times over the exposure.
  static std::vector<cv::Point2f> blur_path(const CameraData &data, CamBase &camera, const cv::Point2f &point, double time, double duration);
  /// Convolution kernel of a displacement path, already flipped for cv::filter2D (which correlates).
  static cv::Mat1f blur_kernel(const std::vector<cv::Point2f> &path);
  static bool make_reference(const cv::Mat1f &image, cv::Point2f point, double time, Reference &reference);
  static bool refine(const cv::Mat1f &image, CamBase &camera, const CameraData &data, const Reference &reference,
                     cv::Point2f &point, Eigen::Matrix2d &covariance, Diagnostics *debug = nullptr);
};
} // namespace ov_core

#endif
