// Optional, bounded diagnostic output for the exposure MVP. GPL-3.0-or-later.
#ifndef OV_CORE_EXPOSURE_DEBUG_H
#define OV_CORE_EXPOSURE_DEBUG_H

#include "ExposurePatch.h"
#include "cam/CamBase.h"
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>

namespace ov_core {
class ExposureDebug {
public:
  struct UpdateObservation {
    double time;
    size_t camera;
    Eigen::Matrix2d covariance;
    Eigen::Vector2d raw_residual, white_residual;
  };

  static ExposureDebug &instance() { static ExposureDebug writer; return writer; }
  bool enabled() const { return active; }

  bool frame(size_t camera, double time) {
    std::lock_guard<std::mutex> guard(mutex);
    observations.flush();
    if (!frame_time.count(camera) || frame_time[camera] != time) {
      frame_time[camera] = time;
      ++frame_count[camera];
    }
    return frame_count[camera] % every == 0 && snapshots < maximum;
  }

  void observation(const CameraData &data, size_t camera_id, size_t id, const cv::Mat1f &image,
                   CamBase &camera, cv::Point2f before, cv::Point2f after, double blur,
                   const Eigen::Matrix2d &cov, const ExposurePatch::Reference *reference,
                   bool attempted, bool success, const ExposurePatch::Diagnostics &d,
                   bool selected_frame, std::set<std::string> &categories, const char *control_category = nullptr) {
    if (!active) return;
    std::lock_guard<std::mutex> guard(mutex);
    std::string category;
    if (success) {
      const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(cov);
      const auto values = eig.eigenvalues();
      category = values.maxCoeff() <= 1.000001 ? "success_floor_identity" :
                 values(1) / values(0) > 1.05 ? "success_anisotropic" : "success_near_isotropic";
    } else if (attempted) category = std::string("fit_failed_") + d.reason;
    else if (blur >= 0.75) category = "blur_no_reference";
    else if (blur < 0) category = "imu_or_projection_unavailable";
    else category = "sharp_default_noise";

    if (control_category) category = std::string("control_") + control_category;
    std::string snapshot;
    // First feature in each category, in every Nth frame. No manual aesthetic
    // selection. CSV still records ALL surviving KLT observations.
    if (selected_frame && blur >= 0.75 && snapshots < maximum && !categories.count(category)) {
      categories.insert(category);
      std::ostringstream name;
      name << "cam" << camera_id << "_id" << id << "_t" << std::fixed << std::setprecision(6) << data.timestamp;
      snapshot = name.str() + ".yml";
      try {
        cv::FileStorage fs(directory + "/" + snapshot, cv::FileStorage::WRITE);
        if (!fs.isOpened()) { snapshot.clear(); }
        else {
          fs << "time" << data.timestamp << "camera" << static_cast<int>(camera_id)
             << "feature_id" << std::to_string(id) << "category" << category
             << "exposure_s" << data.exposure_seconds << "blur_px" << blur
             << "reference_time" << (reference ? reference->time : -1.0)
             << "before_x" << before.x << "before_y" << before.y
             << "after_x" << after.x << "after_y" << after.y
             << "evaluated_x" << d.evaluated_point.x << "evaluated_y" << d.evaluated_point.y
             << "cost_before" << d.cost_before << "cost_after" << d.cost_after
             << "iterations" << d.iterations;
          cv::Mat context;
          cv::getRectSubPix(image, cv::Size(81, 81), before, context);
          fs << "context" << context;
          if (reference && !reference->pixels.empty()) fs << "reference" << reference->pixels;
          if (!d.predicted_before.empty()) fs << "predicted_before" << d.predicted_before;
          if (!d.observed_before.empty()) fs << "observed_before" << d.observed_before;
          if (!d.predicted_after.empty()) fs << "predicted_after" << d.predicted_after;
          if (!d.observed_after.empty()) fs << "observed_after" << d.observed_after;
          cv::Mat1d raw(2,2), sent(2,2);
          for (int r = 0; r < 2; ++r) for (int c = 0; c < 2; ++c) {
            raw(r,c) = d.raw_covariance(r,c); sent(r,c) = cov(r,c);
          }
          fs << "raw_covariance" << raw << "sent_covariance" << sent;
          cv::Mat1d streak = streak_curve(data, camera, before);
          if (!streak.empty()) fs << "streak" << streak;
          ++snapshots;
        }
      } catch (const cv::Exception &e) {
        std::cerr << "[EXPOSURE DEBUG] snapshot failed: " << e.what() << '\n';
        snapshot.clear();
      }
    }
    observations << data.timestamp << ',' << camera_id << ',' << id << ',' << data.exposure_seconds
                 << ',' << blur << ',' << (reference ? reference->time : -1.0) << ',' << category
                 << ',' << attempted << ',' << success << ',' << before.x << ',' << before.y
                 << ',' << after.x << ',' << after.y << ',' << cv::norm(after-before)
                 << ',' << d.raw_covariance(0,0) << ',' << d.raw_covariance(0,1) << ',' << d.raw_covariance(1,1)
                 << ',' << cov(0,0) << ',' << cov(0,1) << ',' << cov(1,1)
                 << ',' << d.cost_before << ',' << d.cost_after << ',' << d.iterations << ',' << snapshot << '\n';
  }

  void update(size_t id, const std::vector<UpdateObservation> &rows, double baseline_variance,
              double chi2, double threshold) {
    if (!active) return;
    std::lock_guard<std::mutex> guard(mutex);
    for (const auto &d : rows) {
      updates << d.time << ',' << d.camera << ',' << id << ',' << baseline_variance
              << ',' << d.covariance(0,0) << ',' << d.covariance(0,1) << ',' << d.covariance(1,1)
              << ',' << d.raw_residual.x() << ',' << d.raw_residual.y()
              << ',' << d.white_residual.x() << ',' << d.white_residual.y()
              << ',' << chi2 << ',' << threshold << ',' << (chi2 <= threshold) << '\n';
    }
    updates.flush();
  }

private:
  bool active = false;
  std::string directory;
  size_t every = 10, maximum = 100, snapshots = 0;
  std::map<size_t, size_t> frame_count;
  std::map<size_t, double> frame_time;
  std::ofstream observations, updates;
  std::mutex mutex;

  static size_t positive_env(const char *name, size_t fallback) {
    const char *value = std::getenv(name);
    if (!value) return fallback;
    char *end = nullptr; long result = std::strtol(value, &end, 10);
    return end && *end == '\0' && result > 0 && result <= 100000 ? static_cast<size_t>(result) : fallback;
  }

  ExposureDebug() {
    const char *value = std::getenv("OV_EXPOSURE_DEBUG_DIR");
    if (!value || !*value) return;
    directory = value;
    every = positive_env("OV_EXPOSURE_DEBUG_EVERY", 10);
    maximum = positive_env("OV_EXPOSURE_DEBUG_MAX", 100);
    observations.open(directory + "/observations.csv");
    updates.open(directory + "/msckf_observations.csv");
    active = observations.good() && updates.good();
    if (!active) {
      std::cerr << "[EXPOSURE DEBUG] Cannot write to " << directory << "; create a writable directory first.\n";
      return;
    }
    observations << std::setprecision(17);
    updates << std::setprecision(17);
    observations << "time,camera,feature_id,exposure_s,blur_px,reference_time,category,attempted,success,"
                    "before_x,before_y,after_x,after_y,correction_px,raw_xx,raw_xy,raw_yy,"
                    "sent_xx,sent_xy,sent_yy,cost_before,cost_after,iterations,snapshot\n";
    updates << "time,camera,feature_id,baseline_variance,used_xx,used_xy,used_yy,raw_residual_x,raw_residual_y,"
               "white_residual_x,white_residual_y,track_chi2,track_threshold,track_gate_passed\n";
    std::cerr << "[EXPOSURE DEBUG] Recording to " << directory << "; diagnostic runs are not timing benchmarks.\n";
  }

  static cv::Mat1d streak_curve(const CameraData &data, CamBase &camera, cv::Point2f point) {
    Eigen::Matrix3d start_to_mid;
    const double start = data.timestamp - 0.5 * data.exposure_seconds;
    if (!ExposurePatch::rotation_between(data, start, data.timestamp, start_to_mid)) return {};
    const Eigen::Vector2d normalized = camera.undistort_d(Eigen::Vector2d(point.x,point.y));
    const Eigen::Vector3d start_ray = start_to_mid.transpose() * Eigen::Vector3d(normalized.x(),normalized.y(),1.0);
    cv::Mat1d curve(7,2);
    for (int k = 0; k < 7; ++k) {
      Eigen::Matrix3d rotation;
      if (!ExposurePatch::rotation_between(data, start, start + data.exposure_seconds*k/6.0, rotation)) return {};
      const Eigen::Vector3d r = rotation * start_ray;
      if (r.z() <= 1e-6) return {};
      const Eigen::Vector2d p = camera.distort_d(r.head<2>()/r.z());
      if (!p.allFinite()) return {};
      curve(k,0) = p.x(); curve(k,1) = p.y();
    }
    return curve;
  }
};
} // namespace ov_core
#endif
