#include "ExposurePatch.h"

#include "cam/CamBase.h"

#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>

using namespace ov_core;

namespace {
constexpr int kReferenceSize = 41;
constexpr int kPatchRadius = 5;
constexpr int kSamples = 7;

bool bilinear(const cv::Mat1f &img, double x, double y, double &value) {
  if (!std::isfinite(x) || !std::isfinite(y) || x < 0 || y < 0 || x >= img.cols - 1 || y >= img.rows - 1)
    return false;
  const int ix = static_cast<int>(x), iy = static_cast<int>(y);
  const double dx = x - ix, dy = y - iy;
  value = (1 - dy) * ((1 - dx) * img(iy, ix) + dx * img(iy, ix + 1)) +
          dy * ((1 - dx) * img(iy + 1, ix) + dx * img(iy + 1, ix + 1));
  return true;
}

Eigen::Vector3d ray(CamBase &camera, const Eigen::Vector2d &p) {
  const Eigen::Vector2d norm = camera.undistort_d(p);
  return Eigen::Vector3d(norm.x(), norm.y(), 1.0);
}

bool project(CamBase &camera, const Eigen::Vector3d &r, Eigen::Vector2d &p) {
  if (r.z() <= 1e-6 || !r.allFinite())
    return false;
  p = camera.distort_d(r.head<2>() / r.z());
  return p.allFinite();
}

struct Motion {
  Eigen::Matrix3d ref_to_mid;
  std::array<Eigen::Matrix3d, kSamples> ref_to_sample;
};

bool model(const cv::Mat1f &image, CamBase &camera, const ExposurePatch::Reference &ref, const Motion &motion,
           cv::Point2f point, Eigen::VectorXd &residual, double &cost) {
  constexpr int n = (2 * kPatchRadius + 1) * (2 * kPatchRadius + 1);
  Eigen::VectorXd predicted(n), observed(n);
  const Eigen::Vector2d midpoint(point.x, point.y);
  Eigen::Vector2d center_ref;
  if (!project(camera, motion.ref_to_mid.transpose() * ray(camera, midpoint), center_ref))
    return false;
  int index = 0;
  for (int y = -kPatchRadius; y <= kPatchRadius; ++y) {
    for (int x = -kPatchRadius; x <= kPatchRadius; ++x, ++index) {
      const Eigen::Vector2d target(point.x + x, point.y + y);
      double target_intensity;
      if (!bilinear(image, target.x(), target.y(), target_intensity))
        return false;
      observed(index) = target_intensity;
      double accum = 0;
      for (const auto &ref_to_t : motion.ref_to_sample) {
        Eigen::Vector2d src;
        if (!project(camera, ref_to_t.transpose() * ray(camera, target), src))
          return false;
        double intensity;
        // The KLT midpoint supplies the inter-frame translation. The rotation
        // supplies the within-exposure deformation of the reference texture.
        if (!bilinear(ref.pixels, (kReferenceSize - 1) * 0.5 + src.x() - center_ref.x(),
                      (kReferenceSize - 1) * 0.5 + src.y() - center_ref.y(), intensity))
          return false;
        accum += intensity;
      }
      predicted(index) = accum / kSamples;
    }
  }
  // Marginalize a per-patch affine brightness change; fit is still evaluated
  // on the raw (non histogram-equalized) image.
  const double mean_p = predicted.mean(), mean_o = observed.mean();
  const Eigen::VectorXd centered_p = predicted.array() - mean_p;
  const double var_p = centered_p.squaredNorm();
  if (var_p < 100.0 * n)
    return false;
  const double gain = centered_p.dot((observed.array() - mean_o).matrix()) / var_p;
  if (gain < 0.4 || gain > 2.5)
    return false;
  residual = observed - (gain * centered_p.array() + mean_o).matrix();
  cost = residual.squaredNorm();
  return std::isfinite(cost);
}
} // namespace

bool ExposurePatch::rotation_between(const CameraData &data, double from, double to, Eigen::Matrix3d &rotation) {
  const auto &samples = data.exposure_imu;
  if (samples.size() < 2 || from + data.cam_to_imu_offset < samples.front().timestamp ||
      to + data.cam_to_imu_offset > samples.back().timestamp || to < from)
    return false;
  rotation.setIdentity();
  double time = from + data.cam_to_imu_offset;
  const double end = to + data.cam_to_imu_offset;
  auto it = std::upper_bound(samples.begin(), samples.end(), time,
                             [](double value, const ImuData &sample) { return value < sample.timestamp; });
  while (time < end - 1e-10 && it != samples.end()) {
    const ImuData &a = *(it - 1), &b = *it;
    const double step_end = std::min(end, b.timestamp);
    if (b.timestamp - a.timestamp > 0.03 || step_end <= time)
      return false;
    const double alpha = (0.5 * (time + step_end) - a.timestamp) / (b.timestamp - a.timestamp);
    const Eigen::Vector3d omega = data.R_ItoC * ((1 - alpha) * a.wm + alpha * b.wm - data.gyro_bias);
    const double angle = omega.norm() * (step_end - time);
    if (!std::isfinite(angle))
      return false;
    if (angle > 1e-12)
      rotation = Eigen::AngleAxisd(-angle, omega.normalized()).toRotationMatrix() * rotation;
    time = step_end;
    if (time >= b.timestamp - 1e-10)
      ++it;
  }
  return time >= end - 1e-9;
}

double ExposurePatch::streak_pixels(const CameraData &data, CamBase &camera, const cv::Point2f &point, double time,
                                    double duration) {
  Eigen::Matrix3d start_to_mid, start_to_end;
  const double start = time - duration * 0.5;
  if (duration <= 0 || !rotation_between(data, start, time, start_to_mid) ||
      !rotation_between(data, start, time + duration * 0.5, start_to_end))
    return -1.0;
  Eigen::Vector2d p0, p1;
  const Eigen::Vector3d midpoint_ray = ray(camera, Eigen::Vector2d(point.x, point.y));
  if (!project(camera, start_to_mid.transpose() * midpoint_ray, p0) ||
      !project(camera, start_to_end * start_to_mid.transpose() * midpoint_ray, p1))
    return -1.0;
  return (p1 - p0).norm();
}

bool ExposurePatch::make_reference(const cv::Mat1f &image, cv::Point2f point, double time, Reference &reference) {
  const int half = (kReferenceSize - 1) / 2;
  if (point.x < half + 1 || point.y < half + 1 || point.x >= image.cols - half - 1 ||
      point.y >= image.rows - half - 1)
    return false;
  Reference candidate;
  cv::getRectSubPix(image, cv::Size(kReferenceSize, kReferenceSize), point, candidate.pixels);
  cv::Scalar mean, sd;
  cv::meanStdDev(candidate.pixels, mean, sd);
  if (sd[0] < 12.0)
    return false;
  candidate.point = point;
  candidate.time = time;
  reference = std::move(candidate);
  return true;
}

bool ExposurePatch::refine(const cv::Mat1f &image, CamBase &camera, const CameraData &data, const Reference &reference,
                           cv::Point2f &point, Eigen::Matrix2d &covariance) {
  if (data.exposure_seconds <= 0 || data.timestamp <= reference.time || data.timestamp - reference.time > 0.35)
    return false;
  Motion motion;
  if (!rotation_between(data, reference.time, data.timestamp, motion.ref_to_mid))
    return false;
  for (int k = 0; k < kSamples; ++k) {
    const double t = data.timestamp + data.exposure_seconds * (double(k) / (kSamples - 1) - 0.5);
    if (!rotation_between(data, reference.time, t, motion.ref_to_sample[k]))
      return false;
  }
  cv::Point2f estimate = point;
  Eigen::Matrix2d hessian;
  Eigen::VectorXd residual;
  double cost = 0.0;
  for (int iter = 0; iter < 6; ++iter) {
    if (!model(image, camera, reference, motion, estimate, residual, cost))
      return false;
    Eigen::MatrixXd J(residual.size(), 2);
    for (int axis = 0; axis < 2; ++axis) {
      cv::Point2f plus = estimate, minus = estimate;
      (axis == 0 ? plus.x : plus.y) += 0.15f;
      (axis == 0 ? minus.x : minus.y) -= 0.15f;
      Eigen::VectorXd rp, rm;
      double cp, cm;
      if (!model(image, camera, reference, motion, plus, rp, cp) ||
          !model(image, camera, reference, motion, minus, rm, cm))
        return false;
      J.col(axis) = (rp - rm) / 0.3;
    }
    hessian = J.transpose() * J;
    if (hessian.determinant() < 1e-5)
      return false;
    const Eigen::Vector2d delta = -(hessian + 1e-3 * Eigen::Matrix2d::Identity()).ldlt().solve(J.transpose() * residual);
    if (!delta.allFinite() || delta.norm() > 2.0)
      return false;
    const cv::Point2f candidate(estimate.x + delta.x(), estimate.y + delta.y());
    Eigen::VectorXd test;
    double next_cost;
    if (!model(image, camera, reference, motion, candidate, test, next_cost) || next_cost > cost * 1.01)
      break;
    estimate = candidate;
    if (delta.norm() < 0.02)
      break;
  }
  // Re-evaluate the curvature at the accepted position, not an earlier iterate.
  if (!model(image, camera, reference, motion, estimate, residual, cost) || cost / residual.size() > 400.0)
    return false;
  Eigen::MatrixXd J(residual.size(), 2);
  for (int axis = 0; axis < 2; ++axis) {
    cv::Point2f plus = estimate, minus = estimate;
    (axis == 0 ? plus.x : plus.y) += 0.15f;
    (axis == 0 ? minus.x : minus.y) -= 0.15f;
    Eigen::VectorXd rp, rm;
    double cp, cm;
    if (!model(image, camera, reference, motion, plus, rp, cp) ||
        !model(image, camera, reference, motion, minus, rm, cm))
      return false;
    J.col(axis) = (rp - rm) / 0.3;
  }
  hessian = J.transpose() * J;
  if (hessian.determinant() < 1e-5)
    return false;
  const double photometric_variance = std::max(9.0, cost / (residual.size() - 4));
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eig(photometric_variance * hessian.inverse());
  if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite() || eig.eigenvalues().maxCoeff() > 25.0)
    return false;
  // Keep a conservative pixel floor until empirical covariance calibration.
  covariance = eig.eigenvectors() * eig.eigenvalues().cwiseMax(1.0).asDiagonal() * eig.eigenvectors().transpose();
  point = estimate;
  return true;
}
