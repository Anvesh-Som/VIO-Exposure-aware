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

  static bool rotation_between(const CameraData &data, double from, double to, Eigen::Matrix3d &rotation);
  static double streak_pixels(const CameraData &data, CamBase &camera, const cv::Point2f &point, double time,
                              double duration);
  static bool make_reference(const cv::Mat1f &image, cv::Point2f point, double time, Reference &reference);
  static bool refine(const cv::Mat1f &image, CamBase &camera, const CameraData &data, const Reference &reference,
                     cv::Point2f &point, Eigen::Matrix2d &covariance);
};
} // namespace ov_core

#endif
